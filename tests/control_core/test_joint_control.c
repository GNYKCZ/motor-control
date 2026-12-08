#include "joint_control.h"
#include "joint_test_plant.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static void check_braking(void)
{
    joint_state_t state = {.speed_hat = 0.16f, .initialized = true, .position_hat = 0.071f};
    joint_sample_t sample = {.position_rad = 0.071f, .elapsed_us = 300000u,
                             .lower_A = -0.014f, .upper_A = 0.014f};
    joint_mpc_result_t plan;
    assert(joint_mpc(&state, &sample, JOINT_PREDICTION_LIMIT_RAD, &plan));
    const float command = plan.control_A;
    assert(plan.angle_limited);
    assert(joint_mpc(&state, &sample, 0.120f, &plan));
    assert(!plan.angle_limited && plan.control_A > command);
    /* 在 100 ms 节点，0.071 + 0.16×0.1 + 0.5×100×0.1²×i ≤ 0.082，至少需要 10 mA 制动。 */
    assert(command <= -0.00999f);
    for (unsigned k = 1; k <= 12; ++k) {
        double t = k * 0.02;
        assert(fabs(0.071 + 0.16 * t + 50.0 * t * t * command) <= 0.082001);
    }
    sample.lower_A = -0.004f;
    assert(!joint_mpc(&state, &sample, JOINT_PREDICTION_LIMIT_RAD, &plan));
    sample.position_rad = -0.083f;
    assert(!joint_mpc(&state, &sample, JOINT_PREDICTION_LIMIT_RAD, &plan));
}

static void check_between_prediction_nodes(void)
{
    for (int sign = -1; sign <= 1; sign += 2) {
        joint_state_t state = {.speed_hat = sign * 0.25f, .control_A = -sign * 0.010f};
        joint_sample_t sample = {.position_rad = sign * 146.0f * JOINT_COUNT_RAD,
                                 .lower_A = state.control_A - 0.002f, .upper_A = state.control_A + 0.002f};
        const double q = fabs(sample.position_rad);
        const double limit = JOINT_PREDICTION_LIMIT_RAD;
        /* 旧节点约束接受最大的可用制动电流 12 mA，但连续极值落在节点之间。 */
        for (unsigned k = 1; k <= 12; ++k) {
            double t = k * 0.02;
            assert(q + 0.25 * t - 0.6 * t * t < limit);
        }
        assert(q + 0.25 * 0.25 / (2.0 * 1.2) > limit + 0.00003);

        joint_mpc_result_t plan;
        assert(!joint_mpc(&state, &sample, JOINT_PREDICTION_LIMIT_RAD, &plan));
        sample.lower_A = -0.014f;
        sample.upper_A = 0.014f;
        assert(joint_mpc(&state, &sample, JOINT_PREDICTION_LIMIT_RAD, &plan));
        double inward_acceleration = -sign * 100.0 * plan.control_A;
        assert(inward_acceleration > 1.2);
        assert(q + 0.25 * 0.25 / (2.0 * inward_acceleration) <= limit + 0.000001);

        sample.position_rad = sign * JOINT_PREDICTION_LIMIT_RAD;
        assert(!joint_mpc(&state, &sample, JOINT_PREDICTION_LIMIT_RAD, &plan));
        state.speed_hat = 0.0f;
        assert(joint_mpc(&state, &sample, JOINT_PREDICTION_LIMIT_RAD, &plan));
        assert(sign * plan.control_A <= 0.0f);
    }
}

static void check_hidden_pulse(void)
{
    joint_state_t positive = {0}, negative = {0};
    float previous_applied = 0.0f, previous_negative = 0.0f;
    for (unsigned k = 0; k < 200; ++k) {
        uint32_t time = k * 10000u;
        joint_sample_t first = joint_observe(&positive, time, 0.0f, 0.8f);
        joint_sample_t second = joint_observe(&negative, time, 0.0f, 0.8f);
        assert(first.lower_A == second.lower_A && first.upper_A == second.upper_A);
        float pulse = joint_disturbance(time);
        /* 相同角度输入下，无论注入符号，ESO 与约束都应给出同一控制输出。 */
        float request = k < 62u ? 0.020f : -0.020f;
        joint_apply(&positive, &first, request, pulse);
        joint_apply(&negative, &second, request, -pulse);
        assert(positive.control_A == negative.control_A && positive.disturbance_hat == negative.disturbance_hat);
        assert(fabsf(positive.control_A) <= 0.0140001f);
        assert(fabsf(positive.applied_A) <= 0.0200001f && fabsf(negative.applied_A) <= 0.0200001f);
        assert(fabsf(positive.applied_A - negative.applied_A - 2.0f * pulse) < 0.0000001f);
        assert(fabsf(positive.applied_A - previous_applied) <= 0.0040001f);
        assert(fabsf(negative.applied_A - previous_negative) <= 0.0040001f);
        previous_applied = positive.applied_A;
        previous_negative = negative.applied_A;
    }
}

static void check_speed_window(void)
{
    joint_state_t state = {0};
    /* 完全静止时，交替 ±1 count。第一拍无历史，第二拍为单拍差分，随后 20 ms 窗口应抵消交替噪声。 */
    for (unsigned k = 0; k < 8; ++k) {
        float q = (k % 2 ? 1.0f : -1.0f) * JOINT_COUNT_RAD;
        joint_sample_t sample = joint_observe(&state, k * 10000u, q, 0.0f);
        const float expected = k == 1u ? 2.0f * JOINT_COUNT_RAD / 0.01f : 0.0f;
        assert(fabsf(sample.speed_rad_s - expected) < 0.000001f);
    }
    state = (joint_state_t){0};
    for (unsigned k = 0; k < 8; ++k) {
        float q = (4.0f - 2.0f * k) * JOINT_COUNT_RAD;
        joint_sample_t sample = joint_observe(&state, k * 10000u, q, 0.8f);
        const float expected = k == 0u ? 0.0f : -2.0f * JOINT_COUNT_RAD / 0.01f;
        assert(fabsf(sample.speed_rad_s - expected) < 0.000001f);
    }
}

static void check_observer(void)
{
    const float poles[] = {0.90f, 0.80f, 0.65f};
    unsigned response_ticks[3];
    double noise_energy[3];
    for (unsigned p = 0; p < 3; ++p) {
        joint_state_t state = {0};
        response_ticks[p] = 0;
        /* 独立解析对象 q=0.5*a*t^2；注入后控制器输入置零，观测应恢复 +0.6 rad/s²。 */
        for (unsigned k = 0; k <= 120; ++k) {
            float t = k * 0.01f;
            float q = roundf((0.3f * t * t) / JOINT_COUNT_RAD) * JOINT_COUNT_RAD;
            (void)joint_observe(&state, 10000u * k, q, poles[p]);
            if (!response_ticks[p] && state.disturbance_hat >= 0.48f) { response_ticks[p] = k; }
        }
        assert(response_ticks[p] && fabsf(state.disturbance_hat - 0.6f) < 0.12f);
        state = (joint_state_t){0};
        noise_energy[p] = 0.0;
        for (unsigned k = 0; k < 120; ++k) {
            float q = k % 2 ? JOINT_COUNT_RAD : 0.0f;
            (void)joint_observe(&state, 10000u * k, q, poles[p]);
            if (k >= 70) { noise_energy[p] += state.disturbance_hat * state.disturbance_hat / 50.0; }
        }
        printf("ESO pole %.2f: step t80=%u ms; injected 1-LSB disturbance RMS=%.4f mA\n",
               poles[p], response_ticks[p] * 10u, sqrt(noise_energy[p]) * 10.0);
    }
    assert(response_ticks[0] > response_ticks[1] && response_ticks[1] > response_ticks[2]);
    assert(noise_energy[0] < noise_energy[1] && noise_energy[1] < noise_energy[2]);
}

static void simulate(unsigned mode, int pulse_direction, bool boundary_case, double baseline[200])
{
    joint_state_t state = {0};
    test_plant_t plant = {0};
    const test_plant_config_t config = {85.0, 12.0, 0.0};
    double max_error = 0.0, endpoint_overshoot = 0.0, squared_error = 0.0;
    int recovery = -1;
    unsigned in_band = 0, angle_limited_count = 0, first_limit_ms = 0;
    double deviation_peak = 0.0, deviation_squared = 0.0;
    const float angle_limit = boundary_case ? JOINT_BOUNDARY_CASE_LIMIT_RAD : JOINT_PREDICTION_LIMIT_RAD;
    for (unsigned k = 0; k < 200; ++k) {
        uint32_t us = k * 10000u;
        float measured = (float)(round(plant.angle * (16384.0 / 6.283185307179586)) * (6.283185307179586 / 16384.0));
        float old = state.applied_A;
        joint_sample_t sample = joint_observe(&state, us, measured, mode == 1 ? 0.0f : 0.8f);
        const joint_reference_t reference = joint_reference(us);
        float control;
        if (mode == 3) {
            joint_mpc_result_t plan;
            assert(joint_mpc(&state, &sample, angle_limit, &plan));
            control = plan.control_A;
            if (plan.angle_limited) {
                if (angle_limited_count == 0u) { first_limit_ms = k * 10; }
                ++angle_limited_count;
            }
            const double v = state.speed_hat;
            const double a = 100.0 * control + state.disturbance_hat;
            double end = measured + 0.24 * v + 0.5 * 0.24 * 0.24 * a;
            assert(fabs(end) <= angle_limit + 0.000001);
            if (a != 0.0) {
                double extremum = -v / a;
                if (extremum > 0.0 && extremum < 0.24) {
                    double angle = measured + 0.5 * v * extremum;
                    assert(fabs(angle) <= angle_limit + 0.000001);
                }
            }
        } else {
            control = joint_pi(&state, &sample, reference, mode == 2);
        }
        joint_apply(&state, &sample, control, pulse_direction * joint_disturbance(us));
        assert(fabsf(state.applied_A) <= 0.0200001f);
        assert(fabsf(state.applied_A - old) <= 0.0040001f);
        assert(fabs(plant.angle) < 256.0 * 6.283185307179586 / 16384.0);
        if (pulse_direction == 0) {
            baseline[k] = measured;
        } else if (k >= 56 && k < 90) {
            double deviation = measured - baseline[k];
            deviation_peak = fmax(deviation_peak, fabs(deviation));
            deviation_squared += deviation * deviation;
        }
        double error = measured - reference.position_rad;
        max_error = fmax(max_error, fabs(error));
        squared_error += error * error;
        if (k >= 150) { endpoint_overshoot = fmax(endpoint_overshoot, -0.060 - measured); }
        if (k >= 70 && k < 90) {
            in_band = fabs(error) <= 0.006 ? in_band + 1 : 0;
            if (in_band == 6 && recovery < 0) { recovery = (int)(k - 75u) * 10; }
        }
        for (unsigned j = 0; j < 10; ++j) {
            test_plant_advance(&plant, config, state.applied_A);
        }
    }
    assert(fabs(plant.angle + 0.060) < 0.018);
    if (boundary_case) { assert(angle_limited_count > 0); }
    printf("mode=%u pulse=%+d boundary=%u angle_limited=%u peak=%.2f mrad rms=%.2f mrad overshoot=%.2f mrad recovery=%d ms\n",
           mode, pulse_direction, (unsigned)boundary_case, angle_limited_count, 1000 * max_error, 1000 * sqrt(squared_error / 200),
           1000 * endpoint_overshoot, recovery);
    if (pulse_direction != 0) {
        printf("  relative to no-pulse: peak=%.2f mrad rms=%.2f mrad\n",
               1000 * deviation_peak, 1000 * sqrt(deviation_squared / 34));
    }
    if (boundary_case) { printf("  first angle constraint at %u ms\n", first_limit_ms); }
}

int main(void)
{
    assert(joint_reference(500000u).position_rad == 0.048f);
    assert(joint_reference(900000u).speed_rad_s == 0.0f);
    assert(joint_reference(1500000u).position_rad == -0.060f);
    assert(joint_disturbance(590000u) == 0.006f);
    assert(joint_disturbance(700000u) == 0.0f);
    check_braking();
    check_between_prediction_nodes();
    check_speed_window();
    check_observer();
    check_hidden_pulse();
    double baseline[200];
    for (unsigned mode = 1; mode <= 3; ++mode) {
        simulate(mode, 0, false, baseline);
        simulate(mode, 1, false, baseline);
        simulate(mode, -1, false, baseline);
    }
    simulate(3, 0, true, baseline);
    return 0;
}
