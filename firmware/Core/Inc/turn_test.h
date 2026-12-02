#ifndef TURN_TEST_H
#define TURN_TEST_H

#include <math.h>

#define TURN_TEST_ANGLE_RAD 1.57079633f
#define TURN_TEST_MAX_OMEGA .9f
#define TURN_TEST_MIN_OMEGA .28f
#define TURN_TEST_SETTLE_MS 150u
#define TURN_TEST_STOP_ERROR_RAD .05235988f
#define TURN_TEST_BENCH_MS 2000u
#define TURN_TEST_LIMIT_MS 5000u

/* Estimate the remaining angle after coast. Resume at low speed if the
   chassis stops outside tolerance, including after an overshoot. */
static inline float turn_test_omega(float heading_error, float gyro_radps)
{
    if (fabsf(heading_error) <= TURN_TEST_STOP_ERROR_RAD) return 0;
    float predicted = heading_error - .12f * gyro_radps;
    if (predicted * heading_error <= 0) return 0;
    float speed = fminf(TURN_TEST_MAX_OMEGA, fmaxf(TURN_TEST_MIN_OMEGA, 2.5f * fabsf(predicted)));
    return copysignf(speed, heading_error);
}

static inline int turn_test_settled(float error, float gyro_radps, float left_mps, float right_mps)
{
    return fabsf(error) <= TURN_TEST_STOP_ERROR_RAD && fabsf(gyro_radps) < .09f
        && fabsf(left_mps) < .01f && fabsf(right_mps) < .01f;
}

#endif
