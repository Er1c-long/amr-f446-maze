#ifndef WHEEL_START_H
#define WHEEL_START_H

#include "app_config.h"
#include <stdbool.h>
#include <math.h>
#include <stdint.h>

typedef struct {
    int direction;
    uint32_t started_ms;
} WheelStart;

/* One breakaway window per standstill and requested direction. A wheel
   that remains stalled cannot renew its window by continuing to request motion. */
static inline float maze_start_duty(WheelStart *state, uint32_t now,
                                    float target, float speed, float duty,
                                    float motor_trim)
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
    uint32_t elapsed = now - state->started_ms;
    float onset = fminf(1.0f, (float)elapsed / LOW_SPEED_ASSIST_DELAY_MS);
    float floor_duty = elapsed < MOTOR_KICK_MS ? MOTOR_KICK_DUTY * onset : 0.0f;
    /* If a slow manoeuvre still has no encoder motion, give that wheel
       one bounded breakaway ramp. A change from arc to pivot in the same
       direction shares the window. Release the extra effort on motion. */
    if (fabsf(target) <= .10f && fabsf(speed) < .003f &&
        elapsed < LOW_SPEED_ASSIST_END_MS) {
        float ramp = fminf(1.0f, fmaxf(0.0f, (float)elapsed - LOW_SPEED_ASSIST_DELAY_MS) /
                                 (LOW_SPEED_ASSIST_FULL_MS - LOW_SPEED_ASSIST_DELAY_MS));
        float bridge_floor = onset * LOW_SPEED_ASSIST_INITIAL_DUTY +
                             ramp * (LOW_SPEED_ASSIST_PEAK_DUTY - LOW_SPEED_ASSIST_INITIAL_DUTY);
        floor_duty = fmaxf(floor_duty, bridge_floor / motor_trim);
    }
    if (floor_duty == 0.0f) return duty;
    return direction * fmaxf(direction * duty, floor_duty);
}
#endif
