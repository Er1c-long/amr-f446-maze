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
    if (fabsf(target) <= .12f && fabsf(speed) < .003f &&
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
/* Keep a straight departure proportional while the slower encoder catches
   up. Latch completion so a subsequent bend never re-enters this ramp. */
static inline void sync_launch(bool *pending, float vl, float vr, float *left, float *right)
{
    if (!*pending || (*left == 0 && *right == 0)) return;
    float peak = fmaxf(fabsf(*left), fabsf(*right));
    float slower = fminf(copysignf(1.f,*left)*vl, copysignf(1.f,*right)*vr);
    if (*left * *right <= 0 || fabsf(*left - *right) > .18f * peak || slower >= .10f) {
        *pending = false;
        return;
    }
    float cap = .105f + fmaxf(0.f, slower);
    if (peak > cap) {
        *left *= cap / peak;
        *right *= cap / peak;
    }
}
/* Release excess drive faster when encoder speed leads the target.
   The extra slew allowance only removes duty in the direction of motion. */
static inline float wheel_duty_step(float applied, float demand, float speed,
                                    float target, float step, bool autonomous)
{
    if (autonomous && applied * speed > 0 && (applied-demand)*speed > 0) {
        float excess = fabsf(speed) - copysignf(1.f,speed)*target;
        float extra = step * .5f * fminf(1.f,fmaxf(0.f,(excess-.03f)/.12f));
        applied -= copysignf(fminf(fabsf(applied),fminf(extra,fabsf(demand-applied))),applied);
    }
    return applied + fminf(step,fmaxf(-step,demand-applied));
}
#endif
