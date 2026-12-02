#ifndef WHEEL_START_H
#define WHEEL_START_H

#include "app_config.h"
#include <math.h>
#include <stdint.h>

typedef struct {
    int direction;
    uint32_t started_ms;
} WheelStart;

/* One breakaway window per standstill and requested direction. A wheel
   that remains stalled cannot renew its window by continuing to request motion. */
static inline float maze_start_duty(WheelStart *state, uint32_t now,
                                    float target, float speed, float duty)
{
    if (fabsf(target) <= .025f || fabsf(speed) >= .015f) {
        state->direction = 0;
        return duty;
    }
    int direction = target > 0 ? 1 : -1;
    if (state->direction != direction) {
        if (fabsf(speed) >= .003f) return duty;
        state->started_ms = now;
        state->direction = direction;
    }
    if (now - state->started_ms >= MOTOR_KICK_MS) return duty;
    return direction * fmaxf(direction * duty, MOTOR_KICK_DUTY);
}
#endif
