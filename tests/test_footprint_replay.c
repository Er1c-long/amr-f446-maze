#include "navigation.h"
#include "lidar_footprint.h"
#include <math.h>
#include <stdint.h>

static const struct {
    unsigned run;
    int offset_ms;
    uint16_t mm[90];
} samples[] = {
#include "field_replay.inc"
};

/* Final state, diagnostic, and counts of translation and rotation commands. */
unsigned replay_result[3][4];

static void replay(unsigned run, bool add_wall, unsigned *result)
{
    NavPose pose = {.35f, .35f, 1.57079633f};
    NavScan scan = {.pose = pose};
    unsigned tick = 0;
    bool started = false;
    nav_reset_maze();
    for (unsigned i = 0; i < sizeof samples / sizeof samples[0]; ++i) {
        if (samples[i].run != run) continue;
        for (unsigned j = 0; j < 90; ++j) {
            unsigned a = j * 4;
            scan.mm[a] = add_wall && a >= 156 && a <= 204 ? 150 : samples[i].mm[j];
        }
        /* Bluetooth transmits a panorama over about 0.5 s. Reuse it between
           panoramas at the navigation period; this is a static replay. */
        for (unsigned frame = 0; frame < 5; ++frame) {
            tick += 100;
            scan.tick = tick;
            nav_scan(&scan, false);
            if (samples[i].offset_ms >= 0 && !started)
                started = nav_start(pose, .35f, 2.45f, tick);
            if (started) {
                nav_step(pose, tick, .28f);
                if (nav_status.v > 0) ++result[2];
                if (nav_status.w != 0) ++result[3];
            }
        }
    }
    result[0] = nav_status.state;
    result[1] = nav_status.drive_reason;
}

int footprint_regression(void)
{
    replay(1, false, replay_result[0]);
    replay(2, false, replay_result[1]);
    replay(2, true, replay_result[2]);
    return !(replay_result[0][2] || replay_result[0][3])
        || !(replay_result[1][2] || replay_result[1][3])
        || replay_result[0][0] == NAV_BLOCKED || replay_result[1][0] == NAV_BLOCKED
        || replay_result[2][2] || replay_result[2][3]
        || !lidar_self_echo(36, 142) || lidar_self_echo(36, 165)
        || lidar_self_echo(38, 145) || lidar_self_echo(180, 150);
}
