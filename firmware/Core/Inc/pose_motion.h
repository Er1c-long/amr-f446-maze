#ifndef POSE_MOTION_H
#define POSE_MOTION_H

#include <stdbool.h>
#include <math.h>
#include "app_config.h"

/* Filtered encoder speeds bridge the gaps between individual pulses. */
static inline bool wheels_moving(float left, float right)
{
    return fabsf(left) >= .015f || fabsf(right) >= .015f;
}

typedef struct {
    float pending_angle, pending_time;
    bool turning;
} IdleTurn;

/* Differential duty corrects measured yaw-rate error on fast, nearly
   straight moves. Sign is in chassis coordinates, also when reversing. */
static inline float straight_yaw_duty(float v,float w,float measured_rate)
{
    if (fabsf(v)<.18f || fabsf(w)>.32f) return 0;
    return fmaxf(-.05f,fminf(.05f,.10f*(w-measured_rate)));
}

/* Right wheel sweeps a radius half a wheelbase outside the axle midpoint. */
static inline float axle_travel_from_right(float right_travel, float yaw_step)
{
    return right_travel - .5f * WHEEL_BASE_M * yaw_step;
}

/* Require sustained signed yaw before integrating with both encoders quiet.
   Release below the lower threshold and retain the onset angle on entry. */
static inline float idle_turn_step(IdleTurn *turn, float rate, float dt)
{
    if (dt <= 0 || dt > .04f || fabsf(rate) < (turn->turning ? .012f : .024f)) {
        *turn = (IdleTurn){0};
        return 0;
    }
    if (turn->turning) return rate * dt;
    if (turn->pending_angle * rate < 0) *turn = (IdleTurn){0};
    turn->pending_angle += rate * dt;
    turn->pending_time += dt;
    if (turn->pending_time < .0599f) return 0;
    turn->turning = true;
    return turn->pending_angle;
}

static inline float heading_increment(IdleTurn *turn, float dl, float dr, float rate, float dt,
                                      bool fresh_imu, bool drive_active,
                                      bool recent_wheel_motion)
{
    if (fresh_imu && !drive_active && !recent_wheel_motion && dl == 0 && dr == 0)
        return idle_turn_step(turn, rate, dt);
    *turn = (IdleTurn){0};
    float gyro_step = rate * dt;
    float encoder_step = (dr - dl) / WHEEL_BASE_M;
    if (!fresh_imu) return encoder_step;
    if (!drive_active && dl == 0 && dr == 0)
        return recent_wheel_motion ? gyro_step : 0.0f;
    return .95f * gyro_step + .05f * encoder_step;
}

#endif
