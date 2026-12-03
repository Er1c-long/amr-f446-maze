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
unsigned replay_result[6][4];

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
            if (run != 5 && samples[i].offset_ms >= 0 && !started)
                started = nav_start(pose, .35f, run>=3 ? 1.75f : 2.45f, tick);
            if (started) {
                nav_step(pose, tick, NAV_OUTBOUND_MAX_MPS);
                if (nav_status.v > 0) ++result[2];
                if (nav_status.w != 0) ++result[3];
            }
        }
    }
    result[0] = nav_status.state;
    result[1] = nav_status.drive_reason;
}

static bool deck_map_regression(void)
{
    /* Place the deck centre at a cell centre; check two opposite headings. */
    const int middle=12*NAV_W+12;
    for(int heading=0;heading<2;heading++){
        int sign=heading ? -1 : 1;
        NavScan scan={.pose={.385f+sign*.025f,.385f,heading*3.14159265f},.tick=100};
        for(unsigned a=0;a<360;a+=4)scan.mm[a]=1500;
        scan.mm[0]=200;
        nav_reset();
        nav_map[middle-sign]=40;       /* Fully within the rear semicircle. */
        nav_map[middle-2*sign]=40;     /* Straddles the curved boundary. */
        nav_scan(&scan,false);
        if(nav_map[middle-sign]>0 || nav_map[middle-2*sign]<8)return false;
        /* Move deck centre 2 cm forward: the entire forward neighbouring
           cell now fits within 10 cm. The next cell contains exterior space. */
        scan.pose.x+=sign*.02f;
        nav_reset();
        nav_map[middle+sign]=40;
        nav_map[middle+2*sign]=40;
        nav_scan(&scan,false);
        if(nav_map[middle+sign]>0 || nav_map[middle+2*sign]<8)return false;
    }
    /* Raw 0 is rear: the laser is 50 mm forward of the deck centre. */
    return lidar_self_echo(0,200) && !lidar_self_echo(0,201)
        && lidar_self_echo(36,165) && lidar_self_echo(324,165)
        && lidar_self_echo(90,86) && lidar_self_echo(270,86)
        && !lidar_self_echo(90,90) && !lidar_self_echo(270,90)
        && !lidar_self_echo(90,140)
        && !lidar_self_echo(180,150);
}

/* Feed the recorded pose throughout the drive, including the pose where
   fault 64 latched. The board reported its pose roughly every 50 ms. */
unsigned moving_replay_result[4], third_replay_result[4];
typedef struct { int ms, x_mm, y_mm, h_mrad; uint16_t mm[90]; } MovingFrame;
static const MovingFrame failed_drive[] = {
#include "moving_cable_replay.inc"
};
static const MovingFrame completed_drive[] = {
#include "third_outbound_replay.inc"
};
static const MovingFrame left_start[] = {
#include "left_start_replay.inc"
};
unsigned left_start_commands[3]; /* moving in first 3s, moving overall, total frames */
static void replay_moving_cable(const MovingFrame *frames, unsigned count, unsigned *result)
{
    nav_reset_maze();
    bool started=false;
    for (unsigned i=0; i<count; i++) {
        NavPose pose={frames[i].x_mm*.001f,frames[i].y_mm*.001f,frames[i].h_mrad*.001f};
        NavScan scan={.pose=pose};
        for (unsigned j=0;j<90;j++) scan.mm[j*4]=frames[i].mm[j];
        for (unsigned k=0;k<5;k++) {
            uint32_t tick=1000+i*500+k*100;
            scan.tick=tick;
            nav_scan(&scan,false);
            if (!started && frames[i].ms>=0)
                started=nav_start(pose,.35f,1.75f,tick);
            if (started) {
                nav_step(pose,tick,NAV_OUTBOUND_MAX_MPS);
                if (frames==left_start) {
                    left_start_commands[2]++;
                    if (nav_status.v>0) {
                        left_start_commands[1]++;
                        if (frames[i].ms<3000) left_start_commands[0]++;
                    }
                }
                if (frames[i].ms>=12000 && nav_status.v>0) result[2]++;
            }
        }
    }
    result[0]=nav_status.state;
    result[1]=nav_status.drive_reason;
    result[3]=nav_map[23*NAV_W+12]>=8;
}

int footprint_regression(void)
{
    unsigned left_result[4]={0};
    replay_moving_cable(left_start,sizeof left_start/sizeof left_start[0],left_result);
    replay_moving_cable(failed_drive,sizeof failed_drive/sizeof failed_drive[0],moving_replay_result);
    replay_moving_cable(completed_drive,sizeof completed_drive/sizeof completed_drive[0],third_replay_result);
    replay(1, false, replay_result[0]);
    replay(2, false, replay_result[1]);
    replay(2, true, replay_result[2]);
    replay(3, false, replay_result[3]);
    bool left_rear_clear = nav_map[10*NAV_W+10]<8;
    replay(4, false, replay_result[4]);
    replay(5, false, replay_result[5]);
    bool cable_clear = nav_map[13*NAV_W+11]<8;
    bool wall_present = false;
    for (int i=0; i<NAV_CELLS; ++i)
        if (i%NAV_W>=24 && nav_map[i]>=8) wall_present=true;
    return moving_replay_result[2]==0 || third_replay_result[2]<54 || !cable_clear || !wall_present || !lidar_self_echo(152,100)
        || lidar_self_echo(152,125) || lidar_self_echo(208,100) || !left_rear_clear || !replay_result[3][2] || !deck_map_regression()
        || !(replay_result[0][2] || replay_result[0][3])
        || !(replay_result[1][2] || replay_result[1][3])
        || replay_result[0][0] == NAV_BLOCKED || replay_result[1][0] == NAV_BLOCKED
        || replay_result[2][2] || replay_result[2][3]
        || !lidar_self_echo(36, 142) || lidar_self_echo(36, 205)
        || !lidar_self_echo(38, 145) || lidar_self_echo(180, 150);
}
