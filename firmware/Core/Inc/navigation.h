#ifndef NAVIGATION_H
#define NAVIGATION_H
#include <stdint.h>
#include <stdbool.h>
#define NAV_W 64
#define NAV_CELLS (NAV_W*NAV_W)
#define NAV_RES .07f
#define NAV_MIN_X (-.49f)
#define NAV_MIN_Y (-.49f)
#define NAV_SCAN_POINTS 90
typedef struct { float x,y,h; } NavPose;
typedef struct { uint16_t mm[360]; uint32_t tick,sequence,origin_epoch,lidar_epoch; NavPose pose, sweep; uint16_t first_angle; } NavScan;
enum { NAV_IDLE, NAV_EXPLORE, NAV_TO_EXIT, NAV_AT_EXIT, NAV_RETURN, NAV_DONE, NAV_BLOCKED, NAV_STOPPED };
enum { DRIVE_OK, WAIT_SCAN, WAIT_PATH, WAIT_CLEARANCE, WAIT_HEADING, NO_PROGRESS, LEG_TIMEOUT };
typedef struct {
 uint32_t state,revision,scans,icp_ok,icp_rejected,plan_count,expanded;
 uint32_t exit_ms,return_ms,scan_tick,stuck_ms;
 float lookahead_x,lookahead_y; /* Local steering target in world metres. */
 float v,w,goal_x,goal_y,icp_rms,correction_x,correction_y,correction_h;
 float exit_x,exit_y,home_x,home_y;
 uint16_t known,occupied,path_cells;
 uint8_t correction_valid, drive_reason, lookahead_valid;
} NavStatus;
/* Single navigation-task owner; copy telemetry under the application's nav mutex. */
extern int8_t nav_map[NAV_CELLS];
extern NavStatus nav_status;
void nav_reset(void);
void nav_reset_maze(void);
bool nav_start(NavPose p,float x,float y,uint32_t tick);
bool nav_explore(NavPose p,uint32_t tick);
void nav_exit_handoff(uint32_t tick,float left,float right);
bool nav_return(uint32_t tick);
void nav_stop(void);
/* Static scans still update the grid and obstacle data. */
void nav_scan(const NavScan *scan,bool refine_pose);
void nav_step_measured(NavPose p,uint32_t tick,float speed_limit,float speed);
void nav_step(NavPose p,uint32_t tick,float speed_limit);
bool nav_active(void);
/* Same A* implementation used by the robot, exposed for deterministic tests. */
bool nav_plan(NavPose p,float gx,float gy,bool frontier,float *wx,float *wy);
uint32_t nav_selftest(void);
#endif
