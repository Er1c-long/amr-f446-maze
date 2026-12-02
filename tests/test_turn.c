#include "turn_test.h"
#include "app_config.h"
#include <assert.h>
#include <stdio.h>

int main(void)
{
    const float full_circle = 6.28318531f;
    const float step = .01f;
    for (int direction = -1; direction <= 1; direction += 2) {
        assert(turn_test_omega(0, 0) == 0);
        assert(turn_test_omega(-direction * .2f, 0) * direction < 0);
        assert(turn_test_omega(direction * .04f, 0) == 0);
        assert(turn_test_omega(direction * .06f, direction * .8f) == 0);
        assert(turn_test_omega(direction * TURN_TEST_ANGLE_RAD, 0) == direction * TURN_TEST_MAX_OMEGA);
        assert(!turn_test_settled(0, .3f, 0, 0));
        assert(!turn_test_settled(0, 0, .03f, 0));

        /* Start near the signed heading boundary and let the wheel rates lag. */
        for (int load = 0; load <= 1; ++load) {
            float start = direction * 3.05f;
            float target = remainderf(start + direction * TURN_TEST_ANGLE_RAD, full_circle);
            float heading = start;
            float rate = 0, shift = 0;
            float response = load ? .24f : .08f;
            float bias = load ? .82f : 1.0f;
            unsigned tick = 0, stable_ms = 0;
            for (; tick < TURN_TEST_LIMIT_MS; tick += 10) {
                float error = remainderf(target - heading, full_circle);
                float w = turn_test_omega(error, rate);
                float measured = WHEEL_BASE_M * rate / 2;
                stable_ms = turn_test_settled(error, rate, -measured, measured) ? stable_ms+10 : 0;
                if (stable_ms >= TURN_TEST_SETTLE_MS) break;
                float left = -WHEEL_BASE_M * w / 2, right = WHEEL_BASE_M * w / 2;
                assert(left * error <= 0 && right * error >= 0);
                assert(fabsf(left) <= .066f && fabsf(right) <= .066f);
                shift += (left + right) * step / 2;
                rate += (bias * w - rate) * step / response;
                heading = remainderf(heading + rate * step, full_circle);
            }
            assert(tick < TURN_TEST_LIMIT_MS && shift == 0);
            float stopped = remainderf(heading + rate * response - target, full_circle);
            assert(fabsf(stopped) < TURN_TEST_STOP_ERROR_RAD+.01f);
        }
    }
    puts("Quarter-turn direction, wrap, target stop, symmetric wheel bounds and lag model passed.");
}
