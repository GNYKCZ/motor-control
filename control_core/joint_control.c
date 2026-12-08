#include "joint_control.h"

static float clamp(float value, float lower, float upper)
{
    return value < lower ? lower : (value > upper ? upper : value);
}

static joint_reference_t segment(uint32_t elapsed_us, float from, float delta, float inverse_s)
{
    float s = (float)elapsed_us * 0.000001f * inverse_s;
    return (joint_reference_t){from + delta * s * s * (3.0f - 2.0f * s),
                              delta * (6.0f * inverse_s) * s * (1.0f - s)};
}

joint_reference_t joint_reference(uint32_t elapsed_us)
{
    if (elapsed_us < 500000u) { return segment(elapsed_us, 0.0f, 0.048f, 2.0f); }
    if (elapsed_us < 900000u) { return (joint_reference_t){0.048f, 0.0f}; }
    if (elapsed_us < 1500000u) { return segment(elapsed_us - 900000u, 0.048f, -0.108f, 5.0f / 3.0f); }
    return (joint_reference_t){-0.060f, 0.0f};
}

float joint_disturbance(uint32_t elapsed_us)
{
    if (elapsed_us < 560000u || elapsed_us >= 700000u) { return 0.0f; }
    const float slope_A_us = JOINT_PULSE_STEP_A / JOINT_PERIOD_US;
    if (elapsed_us < 590000u) { return (float)(elapsed_us - 560000u) * slope_A_us; }
    if (elapsed_us < 670000u) { return JOINT_PULSE_PEAK_A; }
    return (float)(700000u - elapsed_us) * slope_A_us;
}

joint_sample_t joint_observe(joint_state_t *state, uint32_t elapsed_us, float position_rad,
                             float eso_pole)
{
    const float dt = JOINT_PERIOD_US * 0.000001f;
    float speed = 0.0f;
    if (!state->initialized) {
        state->position_hat = position_rad;
        state->initialized = true;
    } else {
        /* 用 20 ms 位移估速。首个差分只有一拍历史，仍按 10 ms 换算。 */
        speed = state->speed_window_ready
            ? (position_rad - state->older_position) * (0.5f / dt)
            : (position_rad - state->previous_position) * (1.0f / dt);
        state->older_position = state->previous_position;
        state->speed_window_ready = true;
        if (eso_pole > 0.0f) {
            /* 零阶保持积分链的预测/校正。三个离散误差极点均为 eso_pole。 */
            float acceleration = JOINT_NOMINAL_GAIN * state->control_A + state->disturbance_hat;
            float predicted = state->position_hat + dt * (state->speed_hat + 0.5f * dt * acceleration);
            float innovation = position_rad - predicted;
            float one_minus_pole = 1.0f - eso_pole;
            float square = one_minus_pole * one_minus_pole;
            state->position_hat = predicted + (1.0f - eso_pole * eso_pole * eso_pole) * innovation;
            state->speed_hat += dt * acceleration + (1.5f / dt) * square * (1.0f + eso_pole) * innovation;
            state->disturbance_hat += (1.0f / (dt * dt)) * square * one_minus_pole * innovation;
        }
    }
    state->previous_position = position_rad;
    /* 无、正、负脉冲均使用同一固定余量，由上一拍控制电流确定可行区间。 */
    float lower = clamp(state->control_A - JOINT_CONTROL_STEP_A, -JOINT_CONTROL_LIMIT_A, JOINT_CONTROL_LIMIT_A);
    float upper = clamp(state->control_A + JOINT_CONTROL_STEP_A, -JOINT_CONTROL_LIMIT_A, JOINT_CONTROL_LIMIT_A);
    return (joint_sample_t){position_rad, speed, lower, upper, elapsed_us};
}

float joint_pi(joint_state_t *state, const joint_sample_t *sample, joint_reference_t reference, bool compensate)
{
#if JOINT_PI_CURRENT_TEST >= 2
    /* 12.5/s × 0.36 A/(rad/s) 接近参考工程静止等效的 4.4 A/rad。 */
    const float position_kp = 12.5f;
    const float speed_limit_rad_s = 0.65f;
    const float speed_kp = 0.36f;
#else
    const float position_kp = 10.0f;
    const float speed_limit_rad_s = 0.30f;
    const float speed_kp = 0.09f;
#endif
    float position_error = reference.position_rad - sample->position_rad;
    float speed_reference = clamp(reference.speed_rad_s + position_kp * position_error, -speed_limit_rad_s, speed_limit_rad_s);
    float error = speed_reference - sample->speed_rad_s;
    float compensation = compensate ? clamp(state->disturbance_hat * (1.0f / JOINT_NOMINAL_GAIN), -0.008f, 0.008f) : 0.0f;
    float proportional = speed_kp * error - compensation;
    float integral = clamp(state->integral_A + (0.10f * JOINT_PERIOD_US * 0.000001f) * error,
                           -JOINT_CONTROL_LIMIT_A, JOINT_CONTROL_LIMIT_A);
    float requested = proportional + integral;
    if ((requested <= sample->upper_A || error < 0.0f) && (requested >= sample->lower_A || error > 0.0f)) {
        state->integral_A = integral;
    }
    return proportional + state->integral_A;
}

enum { MPC_NODES = 12, MPC_NODE_US = 20000 };
#define MPC_HORIZON_S (MPC_NODES * MPC_NODE_US * 0.000001f)

/* 对 q + v*t + (b*i+d)*t²/2 <= limit，取整个预测域中最紧的电流上界。
 * 速度朝向边界时，除终点外，最紧时刻可能是 2*distance/v。调用前排除边界上向外运动。 */
static float mpc_current_upper(float distance, float velocity, float disturbance)
{
    const float horizon = MPC_HORIZON_S;
    if (velocity > 0.0f && 2.0f * distance < velocity * horizon) {
        return (-0.5f * velocity * velocity / distance - disturbance) / JOINT_NOMINAL_GAIN;
    }
    return ((distance - velocity * horizon) * (2.0f / (horizon * horizon)) - disturbance) / JOINT_NOMINAL_GAIN;
}

bool joint_mpc(const joint_state_t *state, const joint_sample_t *sample, float angle_limit_rad,
               joint_mpc_result_t *result)
{
    const float q = sample->position_rad, v = state->speed_hat, d = state->disturbance_hat;
    if (!(q >= -angle_limit_rad && q <= angle_limit_rad)
        || (q == angle_limit_rad && v > 0.0f) || (q == -angle_limit_rad && v < 0.0f)) {
        return false;
    }
    float lower = sample->lower_A, upper = sample->upper_A;
    float angle_lower = -mpc_current_upper(angle_limit_rad + q, -v, -d);
    float angle_upper = mpc_current_upper(angle_limit_rad - q, v, d);
    if (angle_lower > lower) { lower = angle_lower; }
    if (angle_upper < upper) { upper = angle_upper; }
    if (!(lower <= upper)) { return false; }

    float curvature = 0.35f, gradient = -0.35f * state->control_A;
    /* 240 ms 内使用一段常值电流，位置代价在离散节点累计，末节点加入速度代价。 */
    for (uint32_t k = 1; k <= MPC_NODES; ++k) {
        float t = (MPC_NODE_US * 0.000001f) * (float)k;
        float h = 0.5f * t * t * JOINT_NOMINAL_GAIN;
        float free_position = q + t * v + h * (d * (1.0f / JOINT_NOMINAL_GAIN));
        joint_reference_t ref = joint_reference(sample->elapsed_us + k * MPC_NODE_US);
        curvature += h * h;
        gradient += h * (free_position - ref.position_rad);
        if (k == MPC_NODES) {
            float speed_gain = t * JOINT_NOMINAL_GAIN;
            curvature += 0.16f * speed_gain * speed_gain;
            gradient += 0.16f * speed_gain * (v + t * d - ref.speed_rad_s);
        }
    }
    float requested = -gradient / curvature;
    result->control_A = clamp(requested, lower, upper);
    result->angle_limited = result->control_A != clamp(requested, sample->lower_A, sample->upper_A);
    return true;
}

void joint_apply(joint_state_t *state, const joint_sample_t *sample, float control_A, float injection_A)
{
    state->control_A = clamp(control_A, sample->lower_A, sample->upper_A);
    state->applied_A = clamp(state->control_A + injection_A, -JOINT_CURRENT_LIMIT_A, JOINT_CURRENT_LIMIT_A);
}
