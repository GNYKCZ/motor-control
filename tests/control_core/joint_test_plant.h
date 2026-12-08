#ifndef TEST_JOINT_PLANT_H
#define TEST_JOINT_PLANT_H

#include <math.h>

/* 独立的主机对象。固件控制只接收量化后的角度和自身指令。 */
typedef struct {
    double gain, tau_ms, cogging_phase;
} test_plant_config_t;

typedef struct {
    double angle, speed, current;
} test_plant_t;

static inline void test_plant_advance(test_plant_t *plant, test_plant_config_t config, float current_A)
{
    plant->current += (current_A - plant->current) / config.tau_ms;
    const double friction = 0.12 * fmaxf(-1.0f, fminf(1.0f, (float)(plant->speed / 0.025)));
    const double a = config.gain * plant->current - 0.6 * plant->speed - friction
                     - 0.10 * sin(75.0 * plant->angle + config.cogging_phase);
    plant->angle += 0.001 * plant->speed + 0.0000005 * a;
    plant->speed += 0.001 * a;
}

#endif
