#ifndef JOINT_CONTROL_H
#define JOINT_CONTROL_H

#include <stdbool.h>
#include <stdint.h>

#define JOINT_PERIOD_US 10000u
#define JOINT_ACTION_US 2000000u
#define JOINT_COUNT_RAD 0.000383495197f
#define JOINT_CURRENT_STEP_A 0.004f
#define JOINT_PULSE_PEAK_A 0.006f
#define JOINT_PULSE_STEP_A 0.002f
#ifndef JOINT_PI_CURRENT_TEST
#define JOINT_PI_CURRENT_TEST 0
#endif
#if JOINT_PI_CURRENT_TEST >= 2
#if JOINT_PI_CURRENT_TEST == 3
#define JOINT_CURRENT_LIMIT_A 0.800f
#else
#define JOINT_CURRENT_LIMIT_A 0.250f
#endif
#define JOINT_CONTROL_LIMIT_A JOINT_CURRENT_LIMIT_A
#define JOINT_CONTROL_STEP_A 0.015f
#elif JOINT_PI_CURRENT_TEST == 1
/* 单独做无扰动电流余量对照，沿用原控制指令变化率。 */
#define JOINT_CURRENT_LIMIT_A 0.040f
#define JOINT_CONTROL_LIMIT_A JOINT_CURRENT_LIMIT_A
#define JOINT_CONTROL_STEP_A (JOINT_CURRENT_STEP_A - JOINT_PULSE_STEP_A)
#else
#define JOINT_CURRENT_LIMIT_A 0.020f
#define JOINT_CONTROL_LIMIT_A (JOINT_CURRENT_LIMIT_A - JOINT_PULSE_PEAK_A)
#define JOINT_CONTROL_STEP_A (JOINT_CURRENT_STEP_A - JOINT_PULSE_STEP_A)
#endif
#define JOINT_PREDICTION_LIMIT_RAD 0.082f
#define JOINT_BOUNDARY_CASE_LIMIT_RAD 0.065f
#define JOINT_TRACE_ANGLE_LIMITED 2u
#define JOINT_NOMINAL_GAIN 100.0f /* (rad/s²)/A；待辨识的机械模型增益。 */

typedef struct {
    float position_rad, speed_rad_s;
} joint_reference_t;

typedef struct {
    float previous_position, older_position, position_hat, speed_hat, disturbance_hat;
    float integral_A, control_A, applied_A;
    bool initialized, speed_window_ready;
} joint_state_t;

typedef struct {
    float position_rad, speed_rad_s, lower_A, upper_A;
    uint32_t elapsed_us;
} joint_sample_t;

typedef struct {
    float control_A;
    bool angle_limited;
} joint_mpc_result_t;

joint_reference_t joint_reference(uint32_t elapsed_us);
float joint_disturbance(uint32_t elapsed_us);
/* eso_pole=0 关闭观测器。ESO 输入为上一拍限幅后的控制电流，扰动注入在其下游。 */
joint_sample_t joint_observe(joint_state_t *state, uint32_t elapsed_us, float position_rad,
                             float eso_pole);
float joint_pi(joint_state_t *state, const joint_sample_t *sample, joint_reference_t reference, bool compensate);
/* 一维移动封锁 QP。无可行解时由调用方停止实验。 */
bool joint_mpc(const joint_state_t *state, const joint_sample_t *sample, float angle_limit_rad,
               joint_mpc_result_t *result);
void joint_apply(joint_state_t *state, const joint_sample_t *sample, float control_A, float injection_A);

#endif
