#ifndef STRAIGHT_TEST_H
#define STRAIGHT_TEST_H

#include <math.h>
#include "app_config.h"

/* Positive error requests a counter-clockwise correction. */
static inline float straight_yaw_command(float heading_error, float yaw_rate)
{
    float command = HEADING_KP * heading_error - HEADING_KD * yaw_rate;
    return fmaxf(-STRAIGHT_TEST_MAX_OMEGA, fminf(STRAIGHT_TEST_MAX_OMEGA, command));
}

/* Keep both wheel targets within the configured forward cruise speed. */
static inline float straight_speed_command(float yaw_command)
{
    return fmaxf(0, MAX_SPEED_MPS - fabsf(yaw_command) * WHEEL_BASE_M / 2);
}

#endif
