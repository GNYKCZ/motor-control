#include "joint_control.h"
#include "joint_test_plant.h"

#include <assert.h>
#include <float.h>
#include <stdio.h>

enum { STEPS = 200, NODES = 12, FIRST_INTERVALS = 32 };
static const double first_s = JOINT_PERIOD_US / 1000000.0;
static const double horizon_s = 0.240;
static const double count_rad = 6.283185307179586 / 16384.0;

typedef struct { double angle, speed; } motion_t;
typedef struct { double lower, upper; } interval_t;
typedef struct { double first_A, second_A, cost; } plan_t;

static motion_t advance(motion_t start, double a, double time_s)
{
    return (motion_t){start.angle + (start.speed + 0.5 * a * time_s) * time_s,
                      start.speed + a * time_s};
}

static double upper_current(double distance, double speed, double disturbance, double duration)
{
    if (speed > 0.0 && 2.0 * distance < speed * duration) {
        return (-0.5 * speed * speed / distance - disturbance) / JOINT_NOMINAL_GAIN;
    }
    return (2.0 * (distance - speed * duration) / (duration * duration) - disturbance)
           / JOINT_NOMINAL_GAIN;
}

/* 固定时长内整条二次曲线均须位于边界内。 */
static bool constrain_segment(motion_t start, double disturbance, double limit,
                              double duration, interval_t *current)
{
    if (fabs(start.angle) > limit || (start.angle == limit && start.speed > 0.0)
        || (start.angle == -limit && start.speed < 0.0)) {
        return false;
    }
    current->lower = fmax(current->lower, -upper_current(limit + start.angle, -start.speed, -disturbance, duration));
    current->upper = fmin(current->upper, upper_current(limit - start.angle, start.speed, disturbance, duration));
    return current->lower <= current->upper;
}

static void consider_first(const joint_state_t *state, const joint_sample_t *sample,
                           motion_t start, double limit, double first_A, plan_t *best)
{
    const double disturbance = state->disturbance_hat;
    const motion_t mid = advance(start, JOINT_NOMINAL_GAIN * first_A + disturbance, first_s);
    interval_t second = {
        fmax(-JOINT_CONTROL_LIMIT_A, first_A - JOINT_CONTROL_STEP_A),
        fmin(JOINT_CONTROL_LIMIT_A, first_A + JOINT_CONTROL_STEP_A),
    };
    if (!constrain_segment(mid, disturbance, limit, horizon_s - first_s, &second)) {
        return;
    }

    /* 固定第一段后，保持原位置、终端速度和首次电流变化的代价，精确求第二段的最优值。 */
    const double change = first_A - state->control_A;
    double quadratic = 0.0, linear = 0.0, constant = 0.35 * change * change;
    for (unsigned node = 1; node <= NODES; ++node) {
        const double t = (horizon_s / NODES) * node - first_s;
        const motion_t unforced = advance(mid, disturbance, t);
        const joint_reference_t ref = joint_reference(sample->elapsed_us + node * 20000u);
        const double sensitivity = 0.5 * JOINT_NOMINAL_GAIN * t * t;
        const double position_error = unforced.angle - ref.position_rad;
        quadratic += sensitivity * sensitivity;
        linear += position_error * sensitivity;
        constant += position_error * position_error;
        if (node == NODES) {
            const double speed_error = unforced.speed - ref.speed_rad_s;
            const double speed_sensitivity = JOINT_NOMINAL_GAIN * t;
            quadratic += 0.16 * speed_sensitivity * speed_sensitivity;
            linear += 0.16 * speed_error * speed_sensitivity;
            constant += 0.16 * speed_error * speed_error;
        }
    }
    const double second_A = fmax(second.lower, fmin(second.upper, -linear / quadratic));
    const double cost = constant + (2.0 * linear + quadratic * second_A) * second_A;
    if (cost < best->cost) {
        *best = (plan_t){first_A, second_A, cost};
    }
}

static bool solve_two(const joint_state_t *state, const joint_sample_t *sample,
                      double limit, const joint_mpc_result_t *single, plan_t *best)
{
    const motion_t start = {sample->position_rad, state->speed_hat};
    interval_t first = {sample->lower_A, sample->upper_A};
    if (!constrain_segment(start, state->disturbance_hat, limit, first_s, &first)) {
        return false;
    }

    /* 一维均匀候选只提供候选可行证据，未找到时不能断定连续可行集为空。 */
    best->cost = DBL_MAX;
    for (unsigned i = 0; i <= FIRST_INTERVALS; ++i) {
        const double current_A = first.lower + (first.upper - first.lower) * i / FIRST_INTERVALS;
        consider_first(state, sample, start, limit, current_A, best);
    }
    if (single != NULL && single->control_A >= first.lower && single->control_A <= first.upper) {
        consider_first(state, sample, start, limit, single->control_A, best);
    }
    return best->cost < DBL_MAX;
}

/* 独立判据直接代入分段抛物线的两端和驻点，并检查每次电流跳变。 */
static bool segment_fits(motion_t start, double a, double duration, double limit)
{
    if (fabs(start.angle) > limit || fabs(advance(start, a, duration).angle) > limit) {
        return false;
    }
    if (a != 0.0) {
        const double extremum = -start.speed / a;
        if (extremum > 0.0 && extremum < duration) {
            return fabs(advance(start, a, extremum).angle) <= limit;
        }
    }
    return true;
}

static void check_plan(const joint_state_t *state, const joint_sample_t *sample, double limit, plan_t plan)
{
    const double epsilon = 0.000000001;
    assert(fabs(plan.first_A) <= JOINT_CONTROL_LIMIT_A + epsilon);
    assert(fabs(plan.first_A - state->control_A) <= JOINT_CONTROL_STEP_A + epsilon);
    assert(fabs(plan.second_A) <= JOINT_CONTROL_LIMIT_A + epsilon);
    assert(fabs(plan.second_A - plan.first_A) <= JOINT_CONTROL_STEP_A + epsilon);
    const motion_t start = {sample->position_rad, state->speed_hat};
    const double a_first = JOINT_NOMINAL_GAIN * plan.first_A + state->disturbance_hat;
    const double a_second = JOINT_NOMINAL_GAIN * plan.second_A + state->disturbance_hat;
    assert(segment_fits(start, a_first, first_s, limit + epsilon));
    assert(segment_fits(advance(start, a_first, first_s), a_second, horizon_s - first_s, limit + epsilon));
}

typedef enum { SINGLE, TRY_TWO_ON_FAILURE, TWO, ALGORITHMS } algorithm_t;
typedef enum { COMPLETE, SOLVER_STOP, TRAVEL_STOP } run_status_t;
typedef struct {
    run_status_t status;
    unsigned ticks;
    double rms_mrad;
    bool two_rescue;
} run_t;

static run_t simulate(test_plant_config_t config, int noise, int pulse, bool boundary, algorithm_t algorithm)
{
    joint_state_t state = {0};
    test_plant_t plant = {0};
    const float limit = boundary ? JOINT_BOUNDARY_CASE_LIMIT_RAD : JOINT_PREDICTION_LIMIT_RAD;
    double errors_squared = 0.0;
    for (unsigned k = 0; k < STEPS; ++k) {
        const uint32_t time_us = k * JOINT_PERIOD_US;
        const double counts = round(plant.angle / count_rad) + (k % 2 ? noise : -noise);
        const joint_sample_t sample = joint_observe(&state, time_us, (float)(counts * count_rad), 0.80f);
        joint_mpc_result_t single;
        const bool single_ok = joint_mpc(&state, &sample, limit, &single);
        const bool use_two = algorithm == TWO || (algorithm == TRY_TWO_ON_FAILURE && !single_ok);
        plan_t plan;
        bool two_ok = false;
        if (use_two || !single_ok) {
            two_ok = solve_two(&state, &sample, limit, single_ok ? &single : NULL, &plan);
            if (two_ok) { check_plan(&state, &sample, limit, plan); }
        }
        if (!(use_two ? two_ok : single_ok)) {
            return (run_t){SOLVER_STOP, k, 0.0, algorithm == SINGLE && two_ok};
        }
        const float command_A = use_two ? (float)plan.first_A : single.control_A;
        const float previous_A = state.applied_A;
        joint_apply(&state, &sample, command_A, pulse * joint_disturbance(time_us));
        assert(fabsf(state.applied_A) <= JOINT_CURRENT_LIMIT_A + 1e-7f);
        assert(fabsf(state.applied_A - previous_A) <= JOINT_CURRENT_STEP_A + 1e-7f);
        const double error = sample.position_rad - joint_reference(time_us).position_rad;
        errors_squared += error * error;
        for (unsigned tick = 0; tick < 10; ++tick) {
            test_plant_advance(&plant, config, state.applied_A);
            if (fabs(plant.angle) >= 256.0 * count_rad) {
                return (run_t){TRAVEL_STOP, k, 0.0, false};
            }
        }
    }
    return (run_t){COMPLETE, STEPS, 1000.0 * sqrt(errors_squared / STEPS), false};
}

static void compare(bool boundary)
{
    const char *name[ALGORITHMS] = {"single", "two_on_failure", "two"};
    unsigned totals[ALGORITHMS][3] = {{0}};
    unsigned rescues = 0, paired[ALGORITHMS] = {0}, cases = 0;
    double paired_baseline[ALGORITHMS] = {0}, paired_candidate[ALGORITHMS] = {0};
    for (int gain = 70; gain <= 100; gain += 15) {
        for (int lag = 8; lag <= 16; lag += 4) {
            for (int phase = -1; phase <= 1; ++phase) {
                for (int noise = 0; noise <= 1; ++noise) {
                    for (int pulse = boundary ? 0 : -1; pulse <= (boundary ? 0 : 1); ++pulse) {
                        const test_plant_config_t config = {gain, lag, phase};
                        const run_t base = simulate(config, noise, pulse, boundary, SINGLE);
                        rescues += base.two_rescue;
                        ++cases;
                        for (algorithm_t algorithm = SINGLE; algorithm < ALGORITHMS; ++algorithm) {
                            const run_t run = algorithm == SINGLE ? base : simulate(config, noise, pulse, boundary, algorithm);
                            ++totals[algorithm][run.status];
                            if (base.status == COMPLETE && run.status == COMPLETE) {
                                ++paired[algorithm];
                                paired_baseline[algorithm] += base.rms_mrad;
                                paired_candidate[algorithm] += run.rms_mrad;
                            }
                            printf("case boundary=%u gain=%d tau_ms=%d phase=%d noise=%d pulse=%+d method=%s "
                                   "status=%u ticks=%u rms=%.4f snapshot_rescue=%u\n",
                                   (unsigned)boundary, gain, lag, phase, noise, pulse, name[algorithm],
                                   (unsigned)run.status, run.ticks, run.rms_mrad, (unsigned)run.two_rescue);
                        }
                    }
                }
            }
        }
    }
    printf("summary boundary=%u cases=%u rescued_solver_snapshots=%u\n", (unsigned)boundary, cases, rescues);
    for (algorithm_t algorithm = SINGLE; algorithm < ALGORITHMS; ++algorithm) {
        assert(paired[algorithm] > 0);
        printf("summary method=%s complete=%u solver_stop=%u travel_stop=%u paired=%u "
               "paired_rms_mrad=%.3f -> %.3f\n",
               name[algorithm], totals[algorithm][COMPLETE], totals[algorithm][SOLVER_STOP],
               totals[algorithm][TRAVEL_STOP], paired[algorithm],
               paired_baseline[algorithm] / paired[algorithm], paired_candidate[algorithm] / paired[algorithm]);
    }
}

int main(void)
{
    compare(false);
    compare(true);
    return 0;
}
