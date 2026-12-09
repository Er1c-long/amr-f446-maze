#include "navigation.h"
#include "app_config.h"
#include "pose_motion.h"
#include "course_route.h"
#include "dec09_junction.inc"
#include "dec09_margin.inc"
#include "dec09_boundary.inc"
#include "dec09_return_walls.inc"
#include "dec09_corridor_pause.inc"
#include <math.h>
#include <string.h>
#define PI 3.14159265358979323846f
#include "exit_20261204.inc"
#include "wall_end_20261204.inc"
#include "dec08_wait_path.inc"
#include "return_corner_dec08.inc"
#include "corridor_4_0.inc"
#include "interior_wall_scan.inc"
#include "wheel_start.h"
volatile uint32_t test_result[95];
volatile float test_values[16];
volatile uint32_t test_done;
static NavScan scan;
/* Unequal rectangle gives non-symmetric ray geometry for ICP regression. */
static void room(NavPose actual,NavPose estimate,uint32_t tick,bool refine_pose){
 memset(&scan,0,sizeof scan);scan.pose=estimate;scan.tick=tick;
 for(int a=0;a<360;a++){
  float h=actual.h+LIDAR_YAW_RAD+LIDAR_ANGLE_SIGN*a*PI/180;
  float cx=cosf(h),sy=sinf(h),d=10;
  float x=actual.x+cosf(actual.h)*LIDAR_X_M-sinf(actual.h)*LIDAR_Y_M;
 float y=actual.y+sinf(actual.h)*LIDAR_X_M+cosf(actual.h)*LIDAR_Y_M;
  if(cx>.0001f)d=fminf(d,(2.5f-x)/cx);else if(cx<-.0001f)d=fminf(d,(-.4f-x)/cx);
  if(sy>.0001f)d=fminf(d,(2.0f-y)/sy);else if(sy<-.0001f)d=fminf(d,(-.4f-y)/sy);
  if(d>.08f&&d<LIDAR_MAX_M)scan.mm[a]=(uint16_t)(d*1000);
 }
 nav_scan(&scan,refine_pose);
}
/* Last reported sectors at the first fault 64 in each of the two stationary
   starts, maze_logs/20261202-182414-622821.txt. Each composite spans 0.5 s. */
static const uint16_t floor_scans[2][NAV_SCAN_POINTS]={
 {
  87, 80, 77, 94, 54, 77, 92, 89, 67, 1536,
  1636, 1761, 1881, 1539, 951, 939, 863, 863, 808, 1472,
  1752, 876, 2659, 2551, 3114, 9682, 1598, 8725, 1599, 7222,
  1973, 7867, 8337, 8713, 8062, 7575, 7252, 6929, 6661, 6482,
  6311, 6183, 6105, 56, 11880, 11876, 11934, 12039, 12547, 12795,
  13100, 8680, 9259, 7843, 7603, 8337, 8729, 9167, 53, 59,
  12979, 62, 61, 56, 57, 62, 66, 76, 68, 76,
  76, 81, 3534, 3033, 2602, 2288, 2241, 2194, 2016, 1897,
  1786, 1460, 1405, 72, 75, 94, 79, 64, 76, 97
 },
 {
  86, 77, 78, 88, 53, 73, 91, 90, 64, 1530,
  1643, 1768, 1885, 1006, 948, 946, 905, 1494, 1477, 944,
  1756, 1821, 2660, 1490, 1555, 1486, 1494, 8498, 2149, 7222,
  1973, 7855, 8319, 8711, 8073, 7587, 7261, 6936, 6665, 6455,
  6317, 6185, 6091, 63, 11870, 11873, 11930, 12052, 12195, 12780,
  13139, 8701, 9301, 7805, 7581, 8303, 8726, 9241, 52, 69,
  12986, 60, 73, 74, 64, 62, 65, 78, 71, 76,
  77, 79, 3589, 2976, 2620, 2301, 2255, 2207, 2023, 1886,
  1792, 1462, 1396, 74, 76, 93, 78, 65, 78, 99
 }
};
static bool floor_start(unsigned trial,bool external_wall){
 NavPose home={.35f,.35f,PI/2};
 nav_reset();
 memset(&scan,0,sizeof scan);
 scan.pose=home;
 for(unsigned i=0;i<NAV_SCAN_POINTS;i++)scan.mm[i*4]=floor_scans[trial][i];
 if(external_wall){
  for(unsigned a=168;a<=192;a+=4)scan.mm[a]=150;
 }
 for(unsigned i=1;i<=6;i++){
  scan.tick=i*100;
  nav_scan(&scan,false);
 }
 nav_start(home,1.75f,2.45f,scan.tick);
 nav_step(home,scan.tick,MAX_SPEED_MPS);
 return nav_active() && (nav_status.v!=0 || nav_status.w!=0);
}
/* Outbound went around two sides of an open square. The mapped return
   can cross its middle, and an expired scan must interrupt that command. */
static bool reverse_mapped_shortcut(void){
 NavPose home={.65f,.45f,0},p=home;
 uint32_t tick=100;
 nav_reset_maze();room(p,p,tick,false);nav_start(p,1.35f,1.15f,tick);
 for(int i=1;i<=20;i++){
  tick+=100;
  if(i<=10)p.x=home.x+.07f*i;
  else{p.y=home.y+.07f*(i-10);p.h=PI/2;}
  room(p,p,tick,false);memset(nav_map,-10,sizeof nav_map);
  nav_step(p,tick,MAX_SPEED_MPS);
 }
 if(nav_status.state!=NAV_AT_EXIT)return false;
 uint32_t plans=nav_status.plan_count;
 tick+=1000;nav_step(p,tick,MAX_SPEED_MPS);
 if(nav_status.state!=NAV_AT_EXIT || nav_status.v || nav_status.w)return false;
 bool shortcut=false;
 for(unsigned i=0;i<300;i++,tick+=100){
  room(p,p,tick,false);nav_exit_handoff(tick,0,0);nav_step(p,tick,MAX_SPEED_MPS);
  if(nav_status.state==NAV_DONE)return shortcut && hypotf(p.x-home.x,p.y-home.y)<.051f && nav_status.plan_count>plans;
  if(nav_status.state!=NAV_RETURN || nav_status.v>0 || nav_status.v < -MAX_SPEED_MPS)return false;
  float dh=.1f*nav_status.w;
  p.x+=.1f*nav_status.v*cosf(p.h+.5f*dh);
  p.y+=.1f*nav_status.v*sinf(p.h+.5f*dh);
  p.h+=dh;
  if(p.x<1.13f && p.y>.65f)shortcut=true;
 }
 return false;
}
void run_tests(void){
 test_result[0]=nav_selftest();
 nav_reset();room((NavPose){0,0,0},(NavPose){0,0,0},100,true);
 test_result[1]=nav_status.scans!=1||nav_status.known<100||nav_status.correction_valid;
 room((NavPose){0,0,0},(NavPose){.04f,-.02f,.02f},200,true);
 test_values[0]=nav_status.correction_x;test_values[1]=nav_status.correction_y;test_values[2]=nav_status.correction_h;
 test_result[2]=!nav_status.correction_valid||fabsf(nav_status.correction_x+.04f)>.025f||fabsf(nav_status.correction_y-.02f)>.025f||fabsf(nav_status.correction_h+.02f)>.025f;
 /* More than one scan must strengthen endpoint evidence into obstacles. */
 room((NavPose){0,0,0},(NavPose){0,0,0},300,true);
 test_result[3]=nav_status.occupied<15;
 test_result[4]=!nav_start((NavPose){0,0,0},1,1,300);
 test_result[5]=nav_start((NavPose){0,0,0},1,1,300); /* No duplicate mission. */
 nav_step((NavPose){0,0,0},1000,.1f);
 test_result[6]=nav_status.v!=0||nav_status.w!=0; /* Stale scan => zero velocity. */
 nav_step((NavPose){0,0,0},400,.1f);
 test_values[3]=nav_status.v;test_values[4]=nav_status.w;
 test_result[7]=!isfinite(nav_status.v)||!isfinite(nav_status.w)||fabsf(nav_status.w)>NAV_OUTBOUND_MAX_OMEGA+.01f;
 nav_stop();test_result[8]=nav_active()||nav_status.v!=0||nav_status.w!=0;
 /* Return is actual navigation to home, not a pose reset. */
 nav_return(500);room((NavPose){.22f,0,0},(NavPose){.22f,0,0},600,false);memset(nav_map,-10,sizeof nav_map);nav_step((NavPose){.22f,0,0},600,.1f);
 test_result[9]=nav_status.state!=NAV_RETURN||nav_status.v>=0;
 nav_step((NavPose){0,0,0},650,.1f);test_result[10]=nav_status.state!=NAV_DONE||nav_status.return_ms!=150;
 /* Complete mission state transition including automatic return trigger. */
 nav_reset();room((NavPose){0,0,0},(NavPose){0,0,0},100,true);nav_start((NavPose){0,0,0},.25f,0,100);
 room((NavPose){.25f,0,0},(NavPose){.25f,0,0},200,true);nav_step((NavPose){.25f,0,0},200,.1f);
 test_result[11]=nav_status.state!=NAV_AT_EXIT||nav_status.exit_ms!=100;
 nav_exit_handoff(300,0,0);test_result[11]|=nav_status.state!=NAV_AT_EXIT;
 room((NavPose){.25f,0,0},(NavPose){.25f,0,0},300,false);
 nav_exit_handoff(300,.025f,0);test_result[11]|=nav_status.state!=NAV_AT_EXIT;
 nav_exit_handoff(300,0,0);nav_step((NavPose){.25f,0,0},300,.1f);
 test_result[12]=nav_status.state!=NAV_RETURN;
 room((NavPose){0,0,0},(NavPose){0,0,0},1350,false);nav_step((NavPose){0,0,0},1350,.1f);test_result[13]=nav_status.state!=NAV_DONE;
 /* A failed scan must not refresh data age. */
 uint32_t age=nav_status.scan_tick;memset(&scan,0,sizeof scan);scan.tick=1500;nav_scan(&scan,true);
 test_result[14]=nav_status.scan_tick!=age;
 /* Map extent rejection and dynamic obstacle invalidation. */
 float wx,wy;memset(nav_map,-10,sizeof nav_map);
 test_result[15]=nav_plan((NavPose){-1,0,0},0,0,false,&wx,&wy);
 test_result[16]=!nav_plan((NavPose){0,0,0},2,2,false,&wx,&wy);
 int obstacle=(int)((.0f-NAV_MIN_Y)/NAV_RES)*NAV_W+(int)((.0f-NAV_MIN_X)/NAV_RES);nav_map[obstacle]=30;
 test_result[17]=nav_plan((NavPose){0,0,0},2,2,false,&wx,&wy);
 /* A clear straight starts with a bounded acceleration step in both directions. */
 NavPose start={0,0,0},turnaround={0,0,0};
 nav_reset();room(start,start,100,true);memset(nav_map,-10,sizeof nav_map);
 nav_start(start,1,0,100);nav_step(start,100,MAX_SPEED_MPS);
 test_result[18]=nav_status.v<=0 || nav_status.v>.096f;
 for(unsigned i=1;i<=10;i++){
  turnaround.x=.1f*i;room(turnaround,turnaround,100+i*100,false);
  nav_step(turnaround,100+i*100,MAX_SPEED_MPS);
 }
 room(turnaround,turnaround,2200,false);
 nav_exit_handoff(2200,0,0);nav_step(turnaround,2200,MAX_SPEED_MPS);
 test_result[19]=nav_status.v>=0 || nav_status.v<-.096f || fabsf(nav_status.w)>.001f;
 /* Changed stationary scans may update the map but must not steer the pose. */
 NavPose shifted={.04f,-.02f,.02f};
 nav_reset();room(start,start,100,false);room(shifted,start,200,false);
 test_result[20]=nav_status.correction_valid||nav_status.icp_ok||nav_status.icp_rejected||
     nav_status.revision!=2||nav_status.scan_tick!=200||nav_status.known<100;
 room(shifted,shifted,300,true);
 test_result[21]=!nav_status.correction_valid||nav_status.icp_ok!=1;
 room(shifted,start,400,false);
 test_result[22]=nav_status.correction_valid||nav_status.icp_ok!=1||nav_status.scan_tick!=400;
 /* The exact heading update used by the control loop. */
 IdleTurn turn={0};
 test_result[23]=heading_increment(&turn,0,0,(.025f)/.01f,.01f,true,false,false)!=0;
 test_result[24]=fabsf(heading_increment(&turn,0,0,(.02f)/.01f,.01f,true,true,false)-.019f)>.000001f;
 test_result[25]=fabsf(heading_increment(&turn,-.001f,.001f,(.02f)/.01f,.01f,true,false,false)
                        -(.019f+.05f*.002f/WHEEL_BASE_M))>.000001f;
 test_result[26]=fabsf(heading_increment(&turn,0,.001f,(.02f)/.01f,.01f,false,false,true)-.001f/WHEEL_BASE_M)>.000001f;
 test_result[27]=heading_increment(&turn,0,0,(.02f)/.01f,.01f,true,false,true)!=.02f;
 test_result[28]=wheels_moving(0,0)||wheels_moving(.012f,-.014f)||
                 !wheels_moving(-.015f,0)||!wheels_moving(0,.02f);
 IdleTurn still={0};float angle=0;
 for(int i=0;i<3000;i++)angle+=heading_increment(&still,0,0,(i%2?.008f:-.008f),.01f,true,false,false);
 test_result[23]|=angle!=0;
 for(int sign=-1;sign<=1;sign+=2){
  still=(IdleTurn){0};angle=0;
  for(int i=0;i<100;i++)angle+=heading_increment(&still,0,0,sign*PI/2,.01f,true,false,false);
  test_result[23]|=fabsf(angle-sign*PI/2)>.0001f;
  test_result[23]|=heading_increment(&still,0,0,.007f,.01f,true,false,false)!=0;
 }
 still=(IdleTurn){0};
 for(int i=0;i<20;i++)test_result[23]|=heading_increment(&still,0,0,(i%2?.9f:-.9f),.01f,true,false,false)!=0;
 /* Unknown exit: from home pick a reachable frontier, then use mapped home. */
 nav_reset();room(start,start,100,false);
 memset(nav_map,0,sizeof nav_map);
 for(int y=4;y<12;y++)for(int x=4;x<19;x++)nav_map[y*NAV_W+x]=-10;
 test_result[29]=!nav_explore(start,100);
 nav_step(start,150,MAX_SPEED_MPS);
 test_result[30]=nav_status.state!=NAV_EXPLORE||!nav_status.path_cells||
                 (nav_status.v==0&&nav_status.w==0);
 test_result[31]=!nav_return(500)||nav_status.exit_ms!=400;
 room(start,start,540,false);
 nav_step(start,550,MAX_SPEED_MPS);
 test_result[31]|=nav_status.state!=NAV_DONE||nav_status.return_ms!=50;
 test_result[32]=!floor_start(0,false);
 test_result[33]=!floor_start(1,false);
 test_result[34]=floor_start(0,true);
 test_result[35]=floor_start(1,true);
 WheelStart kick={0};
 test_result[36]=maze_start_duty(&kick,5300,.08f,0,.1f,LEFT_MOTOR_TRIM)!=.1f ||
                 maze_start_duty(&kick,5649,.08f,0,.5f,LEFT_MOTOR_TRIM)!=.5f ||
                 maze_start_duty(&kick,6150,.08f,0,.1f,LEFT_MOTOR_TRIM)!=.1f ||
                 maze_start_duty(&kick,7300,.08f,0,.1f,LEFT_MOTOR_TRIM)!=.1f;
 test_result[37]=maze_start_duty(&kick,7310,.08f,.03f,.12f,LEFT_MOTOR_TRIM)!=.12f ||
                 maze_start_duty(&kick,7400,.08f,0,.1f,LEFT_MOTOR_TRIM)!=.1f ||
                 maze_start_duty(&kick,7410,0,0,0,LEFT_MOTOR_TRIM)!=0;
 test_result[38]=maze_start_duty(&kick,7500,-.07f,0,-.1f,LEFT_MOTOR_TRIM)!=-.1f ||
                 maze_start_duty(&kick,7510,-.07f,-.025f,-.18f,LEFT_MOTOR_TRIM)!=-.18f;
 /* The final field log contained frontier targets west of x=0. */
 nav_reset_maze();
 memset(nav_map,-10,sizeof nav_map);
 NavPose field_start={.35f,.35f,PI/2};
 test_result[39]=nav_plan(field_start,-.175f,1.505f,false,&wx,&wy)||
                 !nav_plan(field_start,.35f,2.45f,false,&wx,&wy);
 memset(nav_map,0,sizeof nav_map);
 for(int y=9;y<=32;y++)for(int x=9;x<=15;x++)nav_map[y*NAV_W+x]=-10;
 nav_start(field_start,.35f,2.45f,100);
 test_result[40]=!nav_plan(field_start,.35f,2.45f,true,&wx,&wy)||
                 nav_status.goal_y<1.7f||wy<=field_start.y;
 /* Propagating an in-place turn with the right encoder must not translate the axle. */
 test_result[41]=fabsf(axle_travel_from_right(WHEEL_BASE_M*.1f,.2f))>1e-6f||
                 fabsf(axle_travel_from_right(-.04f,0)+.04f)>1e-6f;
 nav_reset_maze();
 room(field_start,field_start,100,false);
 NavPose offset={field_start.x+.04f,field_start.y-.02f,field_start.h+.02f};
 room(field_start,offset,200,true);
 test_result[42]=!nav_status.correction_valid||nav_status.correction_x>=0||
                 fabsf(nav_status.correction_x)>.025f||fabsf(nav_status.correction_h)>.01f;
 /* Repeat with the fused pose: convergence should continue against the same reference. */
 offset.x+=nav_status.correction_x;offset.y+=nav_status.correction_y;offset.h+=nav_status.correction_h;
 room(field_start,offset,300,true);
 test_result[43]=!nav_status.correction_valid||nav_status.correction_x>=-.002f;
 /* Start region of the last rolling grid at fault 64 (21:51 session).
    From the start, every adjacent unknown cell is beyond the wall margin. */
 static const char start_region[][21]={
  "11001001111111111220",
  "11100111111111111200",
  "11110111111111111220",
  "11110111111111112220",
  "11111111111111112200",
  "11111111111111122000",
  "11111111111111220000",
  "11111111111111111200",
  "11111111111011111120",
  "11111111111211112220",
  "11111111111111112000",
  "11111111111122211000",
  "11111111111222222200",
  "11111111111200000000",
  "11111111111110000000",
  "11111111111110000000",
  "11111111111111000000",
  "11222111111111100000",
  "11102221111111100000",
  "11000001111111110000",
  "11000001111111111000"
 };
 nav_reset_maze();
 NavPose logged={.354f,.362f,1.150f};
 room(logged,logged,100,false);
 memset(nav_map,0,sizeof nav_map);
 for(unsigned y=0;y<sizeof(start_region)/sizeof(start_region[0]);y++){
  for(unsigned x=0;x<20;x++){
   char v=start_region[y][x];
   nav_map[(y+6)*NAV_W+x+6]=v=='1'?-10:v=='2'?20:0;
  }
 }
 nav_start(logged,.35f,2.45f,100);
 test_result[44]=nav_plan(logged,.35f,2.45f,false,&wx,&wy)||
                 !nav_plan(logged,.35f,2.45f,true,&wx,&wy)||
                 wy<=logged.y||nav_status.goal_y<.8f;
 nav_step(logged,100,MAX_SPEED_MPS);
 test_result[45]=!nav_active()||(!nav_status.v&&!nav_status.w);
 nav_map[12*NAV_W+12]=30;
 test_result[46]=nav_plan(logged,.35f,2.45f,true,&wx,&wy);
 /* Right encoder stopped after the clockwise return pivot began on the floor. */
 WheelStart pivot={0};
 test_result[47]=
     maze_start_duty(&pivot,0,-.035f,0,-.20f,RIGHT_MOTOR_TRIM)!=-.20f ||
     fabsf(maze_start_duty(&pivot,149,-.035f,0,-.20f,RIGHT_MOTOR_TRIM)+149.f/150.f*LOW_SPEED_ASSIST_INITIAL_DUTY)>.0001f ||
     maze_start_duty(&pivot,150,-.035f,0,-.20f,RIGHT_MOTOR_TRIM)!=-LOW_SPEED_ASSIST_INITIAL_DUTY ||
     maze_start_duty(&pivot,550,-.087f,0,-.20f,RIGHT_MOTOR_TRIM)!=-LOW_SPEED_ASSIST_PEAK_DUTY ||
     maze_start_duty(&pivot,560,-.087f,-.008f,-.20f,RIGHT_MOTOR_TRIM)!=-.20f ||
     maze_start_duty(&pivot,850,-.087f,0,-.20f,RIGHT_MOTOR_TRIM)!=-.20f ||
     maze_start_duty(&pivot,1500,-.087f,0,-.20f,RIGHT_MOTOR_TRIM)!=-.20f ||
     maze_start_duty(&pivot,1510,0,0,0,RIGHT_MOTOR_TRIM)!=0;
 /* A reversing wheel must coast down before assistance in the new direction. */
 test_result[47] |= maze_start_duty(&pivot,2000,.087f,-.09f,.1f,RIGHT_MOTOR_TRIM)!=.1f ||
                    maze_start_duty(&pivot,2100,.087f,0,.1f,RIGHT_MOTOR_TRIM)!=.1f ||
                    maze_start_duty(&pivot,2250,.087f,0,.1f,RIGHT_MOTOR_TRIM)!=LOW_SPEED_ASSIST_INITIAL_DUTY ||
                    maze_start_duty(&pivot,2260,.087f,.02f,.1f,RIGHT_MOTOR_TRIM)!=.1f;
 test_result[48]=!reverse_mapped_shortcut();
 NavPose arc={.35f,.35f,-PI/4};
 nav_reset_maze();room(arc,arc,100,false);memset(nav_map,-10,sizeof nav_map);
 nav_start(arc,1.05f,.35f,100);nav_step(arc,100,MAX_SPEED_MPS);
 test_result[49]=nav_status.v<=0 || nav_status.v>NAV_ARC_MAX_MPS || nav_status.w<=0;
 arc.h=-PI/2;nav_reset_maze();room(arc,arc,100,false);memset(nav_map,-10,sizeof nav_map);
 nav_start(arc,1.05f,.35f,100);nav_step(arc,100,MAX_SPEED_MPS);
 test_result[49] |= nav_status.v!=0 || nav_status.w<=0; /* acquire initial transverse heading */
 arc.h=PI;nav_reset_maze();room(arc,arc,100,false);memset(nav_map,-10,sizeof nav_map);
 nav_start(arc,1.05f,.35f,100);nav_step(arc,100,MAX_SPEED_MPS);
 test_result[49] |= nav_status.v!=0;
 /* Known course from the supplied wall plan, starting north. */
 const uint8_t known[]={10,15,16,21,22,23,24,19,18,13,12,17};
 uint8_t route[25];
 unsigned hops=course_path(5,17,PI/2,route);
 test_result[50]=hops!=sizeof known || memcmp(route,known,sizeof known)!=0;
 /* Same endpoints and distance, different best first step for each heading. */
 hops=course_path(0,11,0,route);
 test_result[50] |= hops!=5 || route[0]!=1;
 hops=course_path(0,11,PI/2,route);
 test_result[50] |= hops!=5 || route[0]!=5;
 /* Only a fresh, aligned, mapped straight can use the high-speed profile. */
 NavPose east={.35f,.35f,0};
 nav_reset_maze();room(east,east,100,false);memset(nav_map,-10,sizeof nav_map);
 nav_start(east,1.05f,.35f,100);
 nav_step(east,100,NAV_OUTBOUND_MAX_MPS);
 test_result[51]=nav_status.v>NAV_MANEUVER_MAX_MPS;
 for(unsigned tick=200;tick<=800;tick+=100){
  room(east,east,tick,false);nav_step(east,tick,NAV_OUTBOUND_MAX_MPS);
 }
 test_result[51] |= nav_status.v<=NAV_MANEUVER_MAX_MPS || nav_status.v>NAV_OUTBOUND_MAX_MPS || nav_status.w!=0;
 nav_step(east,1000,NAV_OUTBOUND_MAX_MPS);
 test_result[51] |= nav_status.v>NAV_MANEUVER_MAX_MPS;
 /* A live return inside the straight stopping corridor revokes cruise even
    before repeated hits can mark that endpoint occupied in the map. */
 scan.mm[180]=350;scan.tick=1050;nav_scan(&scan,false);
 nav_step(east,1050,NAV_OUTBOUND_MAX_MPS);
 test_result[51] |= nav_status.v>NAV_MANEUVER_MAX_MPS;
 /* Last stopped pose and occupancy from the Dec 4 field log. */
 NavPose stalled={1.728f,2.649f,-1.384f};
 nav_reset_maze();
 NavScan field={.pose=stalled,.tick=100};
 for(unsigned a=0;a<90;a++)field.mm[4*a]=exit_ranges[a];
 nav_scan(&field,false);
 for(int y=0;y<64;y++)for(int x=0;x<64;x++)
  nav_map[y*64+x]=exit_rows[y][x]=='2'?20:exit_rows[y][x]=='1'?-10:0;
 nav_start(stalled,1.75f,2.45f,100);
 nav_step(stalled,100,NAV_OUTBOUND_MAX_MPS);
 test_result[52]=nav_status.state!=NAV_TO_EXIT || !nav_status.lookahead_valid ||
    (!nav_status.v && !nav_status.w) || hypotf(nav_status.goal_x-1.75f,nav_status.goal_y-2.45f)>=.12f;
 /* Integrate commands in this frozen world map through the arrival event. */
 for(unsigned tick=200;tick<=10100 && nav_active();tick+=100){
  float dh=.1f*nav_status.w;
  stalled.x+=.1f*nav_status.v*cosf(stalled.h+.5f*dh);
  stalled.y+=.1f*nav_status.v*sinf(stalled.h+.5f*dh);
  stalled.h+=dh;
  nav_status.scan_tick=tick;
  nav_step(stalled,tick,NAV_OUTBOUND_MAX_MPS);
 }
 test_result[52]|=nav_status.state!=NAV_AT_EXIT;
 int wall=42*64+35;
 nav_reset_maze();
 test_result[53]=nav_map[wall]!=0 || nav_active() || nav_status.scan_tick!=0;
 nav_reset();nav_reset_maze();
 test_result[53]|=nav_map[wall]!=0;
 /* Last pose before fault 64 at the wall end. Cross the inflation boundary
    and hand control back to the regular planner on the recorded map. */
 NavPose tip={.902f,2.105f,1.097f};
 nav_reset_maze();
 NavScan tip_scan={.pose=tip,.tick=100};
 for(int a=0;a<90;a++)tip_scan.mm[4*a]=wall_end_ranges[a];
 nav_scan(&tip_scan,false);
 for(int y=0;y<64;y++)for(int x=0;x<64;x++)
  nav_map[y*64+x]=wall_end_rows[y][x]=='2'?20:wall_end_rows[y][x]=='1'?-10:0;
 nav_start(tip,1.75f,2.45f,100);
 nav_step(tip,100,NAV_OUTBOUND_MAX_MPS);
 test_result[54]=nav_status.v<=0||nav_status.v>.06f||nav_status.w!=0;
 NavPose away=tip;
 for(unsigned tick=200;tick<=1100&&!nav_status.lookahead_valid;tick+=100){
  away.x+=nav_status.v*.1f*cosf(away.h);away.y+=nav_status.v*.1f*sinf(away.h);
  away.h+=nav_status.w*.1f;nav_status.scan_tick=tick;
  nav_step(away,tick,NAV_OUTBOUND_MAX_MPS);
 }
 test_result[54]|=!nav_status.lookahead_valid||away.x<=tip.x;
 tip.h=PI;nav_status.scan_tick=1200;nav_step(tip,1200,NAV_OUTBOUND_MAX_MPS);
 test_result[55]=nav_status.v!=0;
 tip.x-=.012f;nav_status.scan_tick=1300;nav_step(tip,1300,NAV_OUTBOUND_MAX_MPS);
 test_result[55]|=nav_status.v!=0||nav_status.w!=0;
 tip=tip_scan.pose;
 tip_scan.mm[180]=150;tip_scan.tick=1400;nav_scan(&tip_scan,false);
 nav_map[37*64+16]=20;
 nav_step(tip,1400,NAV_OUTBOUND_MAX_MPS);
 test_result[56]=nav_status.v!=0||nav_status.w!=0;
 /* 16:07 field run repeatedly asked for an ineffective 21 mm/s pivot here. */
 NavPose corridor={.485f,1.222f,1.497f};
 nav_reset_maze();
 NavScan corridor_scan={.pose=corridor,.tick=100};
 for(int a=0;a<90;a++)corridor_scan.mm[4*a]=corridor_ranges[a];
 nav_scan(&corridor_scan,false);
 for(int y=0;y<64;y++)for(int x=0;x<64;x++)
  nav_map[y*64+x]=corridor_rows[y][x]=='2'?20:corridor_rows[y][x]=='1'?-10:0;
 nav_start(corridor,3.15f,.35f,100);
 nav_step(corridor,100,NAV_OUTBOUND_MAX_MPS);
 test_result[57]=nav_status.v<=0 && fabsf(nav_status.w)*WHEEL_BASE_M*.5f<=.025f;
 /* Logged right wall tip shares a map cell with rays reaching the far wall. */
 NavPose interior={1.900f,1.454f,1.555f};
 nav_reset_maze();
 memset(nav_map,-40,sizeof nav_map);
 memset(&scan,0,sizeof scan);
 scan.pose=interior;
 memcpy(scan.mm,interior_wall_scan,sizeof interior_wall_scan);
 for(unsigned i=1;i<=16;i++){scan.tick=i*100;nav_scan(&scan,false);}
 test_result[58]=nav_map[27*64+36]<8 ||
                 (nav_map[27*64+46]<8 && nav_map[28*64+46]<8);
 /* Remove the old four-degree sample. Real returns either side must survive. */
 nav_reset_maze();memset(nav_map,-40,sizeof nav_map);
 scan.mm[272]=894;
 for(unsigned i=1;i<=16;i++){scan.tick=i*100;nav_scan(&scan,false);}
 test_result[59]=nav_map[27*64+36]<8;
 for(unsigned a=271;a<=273;a++)scan.mm[a]=894;
 for(unsigned i=17;i<=48;i++){scan.tick=i*100;nav_scan(&scan,false);}
 test_result[59]|=nav_map[27*64+36]>=8;
 /* Field runs 2 and 3: 60 mm/s near a wall end. Physical PWM is
    calibrated per bridge, including when just one wheel is stationary. */
 WheelStart slow_l={0},slow_r={0};
 maze_start_duty(&slow_l,100,.060f,0,.20f,LEFT_MOTOR_TRIM);
 maze_start_duty(&slow_r,100,.060f,0,.20f,RIGHT_MOTOR_TRIM);
 float l_pwm=maze_start_duty(&slow_l,650,.060f,0,.20f,LEFT_MOTOR_TRIM)*LEFT_MOTOR_TRIM;
 float r_pwm=maze_start_duty(&slow_r,650,.060f,0,.20f,RIGHT_MOTOR_TRIM)*RIGHT_MOTOR_TRIM;
 test_result[60]=fabsf(l_pwm-LOW_SPEED_ASSIST_PEAK_DUTY)>.0001f ||
                 fabsf(r_pwm-l_pwm)>.0001f ||
                 maze_start_duty(&slow_l,660,.060f,.016f,.20f,LEFT_MOTOR_TRIM)!=.20f ||
                 maze_start_duty(&slow_r,660,.060f,0,.20f,RIGHT_MOTOR_TRIM)!=LOW_SPEED_ASSIST_PEAK_DUTY;
 /* Blocked wheel: no rearming on the same request; STOP drops the boost.
    The successful run progressed to a fast arc; it needs no extended kick. */
 test_result[61]=maze_start_duty(&slow_r,950,.060f,0,.20f,RIGHT_MOTOR_TRIM)!=.20f ||
                 maze_start_duty(&slow_r,1600,.060f,0,.20f,RIGHT_MOTOR_TRIM)!=.20f ||
                 maze_start_duty(&slow_r,1610,0,0,0,RIGHT_MOTOR_TRIM)!=0;
 maze_start_duty(&slow_r,1700,.280f,0,.20f,RIGHT_MOTOR_TRIM);
 test_result[61]|=maze_start_duty(&slow_r,2250,.280f,0,.20f,RIGHT_MOTOR_TRIM)!=.20f;
 /* Clear, long straight: ramp to the cruise cap; shrink the permitted
    speed when the braking horizon ends. Stale scans must stop immediately. */
 NavPose lane={.35f,.35f,0};
 nav_reset_maze();room(lane,lane,100,false);memset(nav_map,-10,sizeof nav_map);
 for(unsigned a=0;a<360;a++)scan.mm[a]=3500;
 nav_scan(&scan,false);memset(nav_map,-10,sizeof nav_map);
 nav_start(lane,3.15f,.35f,100);
 for(unsigned tick=100;tick<=1300;tick+=100){
  nav_status.scan_tick=tick;
  nav_step(lane,tick,NAV_OUTBOUND_MAX_MPS);
 }
 test_result[62]=fabsf(nav_status.v-NAV_OUTBOUND_MAX_MPS)>.001f;
 lane.x=2.70f;
 room(lane,lane,1400,false);
 nav_step(lane,1400,NAV_OUTBOUND_MAX_MPS);
 test_result[62]|=nav_status.v>=.62f;
 nav_step(lane,1800,NAV_OUTBOUND_MAX_MPS);
 test_result[62]|=nav_status.v!=0 || nav_status.w!=0;
 /* Same yaw disturbance needs the same chassis torque in either direction. */
 test_result[63]=straight_yaw_duty(.30f,0,.18f)>=0 ||
                 straight_yaw_duty(-.30f,0,.18f)>=0 ||
                 straight_yaw_duty(-.30f,0,-.18f)<=0 ||
                 straight_yaw_duty(.30f,1,0)!=0 ||
                 straight_yaw_duty(.06f,0,.8f)!=0 ||
                 fabsf(straight_yaw_duty(.70f,0,2))>.051f;
 /* A diagonal-only chain touching at grid vertices is not a passage.
    Open both flanks of each crossing and the same goal becomes reachable. */
 NavPose diagonal={.385f,.385f,PI/4};
 nav_reset_maze();room(diagonal,diagonal,100,false);
 memset(nav_map,0,sizeof nav_map);
 int first=(int)((diagonal.y-NAV_MIN_Y)/NAV_RES)*NAV_W+(int)((diagonal.x-NAV_MIN_X)/NAV_RES);
 for(int i=0;i<=7;i++)nav_map[first+i*(NAV_W+1)]=-10;
 nav_start(diagonal,.875f,.875f,100);
 nav_step(diagonal,100,MAX_SPEED_MPS);
 test_result[64]=nav_status.state==NAV_TO_EXIT;
 for(int i=0;i<7;i++){
  nav_map[first+i*(NAV_W+1)+1]=-10;
  nav_map[first+i*(NAV_W+1)+NAV_W]=-10;
 }
 nav_step(diagonal,200,MAX_SPEED_MPS);
 test_result[64]|=nav_status.state!=NAV_TO_EXIT || !nav_status.lookahead_valid ||
                  hypotf(nav_status.lookahead_x-.875f,nav_status.lookahead_y-.875f)>.01f;
 /* December 8, (0,0) to (3,2). At the recorded stop the planner should
    find a verified translation or a heading leading to a clear step. */
 NavPose stranded={1.356f,.479f,-.437f};
 nav_reset_maze();nav_start((NavPose){.35f,.35f,PI/2},2.45f,1.75f,100);
 scan.pose=stranded;scan.tick=200;memcpy(scan.mm,dec08_mm,sizeof scan.mm);
 nav_scan(&scan,false);
 for(int y=0;y<NAV_W;y++)for(int x=0;x<NAV_W;x++)
  nav_map[y*NAV_W+x]=dec08_rows[y][x]=='2'?20:dec08_rows[y][x]=='1'?-10:0;
 nav_step(stranded,200,NAV_OUTBOUND_MAX_MPS);
 test_result[65]=!nav_active() || (nav_status.v==0 && nav_status.w==0);
 /* A newly mapped wall spans the return corridor. No reverse translation
    may be issued into it, even though outbound crossed this area. */
 NavPose departure={1.40f,1.05f,0};
 nav_reset_maze();nav_start((NavPose){.35f,1.05f,0},departure.x,departure.y,100);
 room(departure,departure,200,false);memset(nav_map,-10,sizeof nav_map);
 nav_step(departure,200,MAX_SPEED_MPS);nav_return(1200);
 room(departure,departure,1300,false);
 for(int y=0;y<NAV_W;y++)nav_map[y*NAV_W+(int)((1.19f-NAV_MIN_X)/NAV_RES)]=30;
 nav_step(departure,1300,MAX_SPEED_MPS);
 test_result[66]=nav_status.v!=0;
 /* Accelerating into a visible bend uses bounded command increments.
    Losing the scan bypasses smoothing and revokes both commands. */
 NavPose bend={.65f,.65f,.30f};
 nav_reset_maze();room(bend,bend,100,false);memset(nav_map,-10,sizeof nav_map);
 nav_start(bend,1.75f,.65f,100);
 float pv=0,pw=0;
 for(unsigned tick=100;tick<=600;tick+=100){
  room(bend,bend,tick,false);nav_step(bend,tick,NAV_OUTBOUND_MAX_MPS);
  test_result[67]|=nav_status.v<=0 || nav_status.w>=0 ||
                   nav_status.v-pv>.096f || fabsf(nav_status.w-pw)>.481f;
  pv=nav_status.v;pw=nav_status.w;
 }
 nav_step(bend,1000,NAV_OUTBOUND_MAX_MPS);
 test_result[67]|=nav_status.v!=0 || nav_status.w!=0;
 /* Approaching the right-angle bend on the measured run. The local guide
    should already lead into the next corridor while the wheels translate. */
 NavPose entry={2.948f,.354f,.057f},origin={.35f,.35f,PI/2};
 nav_reset_maze();scan.pose=entry;scan.tick=100;
 memcpy(scan.mm,corner_scan,sizeof scan.mm);nav_scan(&scan,false);
 for(unsigned i=0;i<NAV_CELLS;i++)nav_map[i]=corner_map[i/64][i%64]=='2'?20:corner_map[i/64][i%64]=='1'?-10:0;
 nav_start(entry,3.15f,3.15f,100);
 nav_status.v=.45f;
 nav_step(entry,100,NAV_OUTBOUND_MAX_MPS);
 test_result[68]=!nav_status.lookahead_valid || nav_status.v<.12f || nav_status.w<=0 || nav_status.lookahead_y<=entry.y+.06f;
 /* The stalled scan includes an unmasked 84 mm return. Even after the
    watchdog expires this geometry must not produce a wheel command. */
 NavPose stopped={2.907f,2.856f,.212f};
 nav_reset_maze();scan.pose=stopped;scan.tick=100;memcpy(scan.mm,blocked_scan,sizeof scan.mm);
 nav_scan(&scan,false);
 for(unsigned i=0;i<NAV_CELLS;i++)nav_map[i]=blocked_map[i/64][i%64]=='2'?20:blocked_map[i/64][i%64]=='1'?-10:0;
 nav_start(origin,3.15f,3.15f,100);nav_return(100);
 for(unsigned tick=200;tick<=16200;tick+=100){
  nav_status.scan_tick=tick;nav_step(stopped,tick,NAV_OUTBOUND_MAX_MPS);
  test_result[69]|=nav_status.v!=0 || nav_status.w!=0;
 }
 test_result[69]|=nav_status.state!=NAV_BLOCKED;
 /* Last moving approach before the close return. */
 NavPose approach={2.948f,2.874f,.271f};
 nav_reset_maze();scan.pose=approach;scan.tick=100;memcpy(scan.mm,approach_scan,sizeof scan.mm);
 nav_scan(&scan,false);
 for(unsigned i=0;i<NAV_CELLS;i++)nav_map[i]=approach_map[i/64][i%64]=='2'?20:approach_map[i/64][i%64]=='1'?-10:0;
 nav_start(origin,3.15f,3.15f,100);nav_return(100);
 nav_step(approach,100,NAV_OUTBOUND_MAX_MPS);
 test_result[70]=!nav_status.lookahead_valid || nav_status.v>=0 || nav_status.w>=0;
 /* A verified opening to the north precedes the long loop to the east. */
 NavPose junction={2.423f,.352f,-.067f};
 nav_reset_maze();scan.pose=junction;scan.tick=100;
 memcpy(scan.mm,junction_scan,sizeof scan.mm);nav_scan(&scan,false);
 for(unsigned i=0;i<NAV_CELLS;i++)nav_map[i]=junction_rows[i/64][i%64]=='2'?20:junction_rows[i/64][i%64]=='1'?-10:0;
 nav_start(junction,2.45f,1.75f,100);
 nav_step(junction,100,NAV_OUTBOUND_MAX_MPS);
 test_result[71]=!nav_status.lookahead_valid || nav_status.lookahead_y<junction.y+.24f;
 NavPose trapped={2.617f,2.852f,1.563f};
 nav_reset_maze();scan.pose=trapped;scan.tick=100;
 memcpy(scan.mm,margin_scan,sizeof scan.mm);nav_scan(&scan,false);
 for(unsigned i=0;i<NAV_CELLS;i++)nav_map[i]=margin_rows[i/64][i%64]=='2'?20:margin_rows[i/64][i%64]=='1'?-10:0;
 nav_start(trapped,3.15f,3.15f,100);nav_step(trapped,100,NAV_OUTBOUND_MAX_MPS);
 test_result[72]=nav_status.v==0 && fabsf(nav_status.w)<.40f;
 /* Integrate one control interval, then recheck the same stationary walls. */
 trapped.h+=nav_status.w*.1f;
 nav_step(trapped,200,NAV_OUTBOUND_MAX_MPS);
 test_result[72]|=nav_status.v<=0;
 nav_map[wall]=20;nav_return(200);
 test_result[73]=nav_map[wall]!=20;
 nav_stop();nav_start(origin,2.45f,1.75f,300);
 test_result[73]|=nav_map[wall]!=0 || nav_status.scans!=0;
 /* Cold start toward the east with realistic angular lag. Count heading
    overshoot and require the controller to leave the turn and translate. */
 nav_reset_maze();NavPose launch=origin;float rate=0,min_heading=PI;
 /* Use an explicitly eastern goal to exercise departure yaw without a layout prior. */
 nav_start(launch,2.45f,launch.y,100);
 for(unsigned tick=100;tick<3100;tick+=100){
  room(launch,launch,tick,false);
  nav_step(launch,tick,NAV_OUTBOUND_MAX_MPS);
  rate+=.35f*(nav_status.w-rate);launch.h+=rate*.1f;
  launch.x+=nav_status.v*.1f*cosf(launch.h);launch.y+=nav_status.v*.1f*sinf(launch.h);
  min_heading=fminf(min_heading,launch.h);
 }
 test_result[74]=launch.x<.55f || min_heading<-.25f;
 NavPose pause={1.626f,.374f,-.930f};
 nav_reset_maze();nav_start(origin,2.45f,1.75f,100);
 memset(&scan,0,sizeof scan);scan.pose=pause;memcpy(scan.mm,pause_mm,sizeof scan.mm);
 unsigned active=0;
 for(unsigned tick=100;tick<2500;tick+=100){
  scan.tick=tick;nav_scan(&scan,false);
  for(unsigned i=0;i<NAV_CELLS;i++)nav_map[i]=pause_rows[i/64][i%64]=='2'?20:pause_rows[i/64][i%64]=='1'?-10:0;
  nav_step(pause,tick,NAV_OUTBOUND_MAX_MPS);
  if(nav_status.w!=0 || nav_status.v!=0)active++;
 }
 test_result[75]=active<10;
 /* A rotating, translating scan of a straight wall should occupy the same
    grid column across the sweep. Its raw angles wrap through bin zero. */
 nav_reset_maze();memset(&scan,0,sizeof scan);scan.tick=100;scan.first_angle=240;
 scan.pose=(NavPose){.7f,.9f,0};scan.sweep=(NavPose){.06f,.02f,.30f};
 for(unsigned i=0;i<360;i++){
  float phase=((i+360-scan.first_angle)%360)/360.f-.5f,h=phase*scan.sweep.h;
  float bx=scan.pose.x+phase*scan.sweep.x+LIDAR_X_M*cosf(h);
  float dx=cosf(h+LIDAR_YAW_RAD+LIDAR_ANGLE_SIGN*i*PI/180);
  if(dx>.55f)scan.mm[i]=(unsigned short)(1000*(1.785f-bx)/dx+.5f);
 }
 nav_scan(&scan,false);
 unsigned hits=0;
 for(unsigned i=0;i<NAV_CELLS;i++)if(nav_map[i]>0){
  hits++;float x=NAV_MIN_X+(i%64+.5f)*NAV_RES;
  if(fabsf(x-1.785f)>.01f)test_result[76]=1;
 }
 test_result[76]|=hits<10;
 /* Home is separated from the robot by unknown space. An unrelated open
    frontier to the east must never become the return driving target. */
 NavPose house={.70f,1.05f,0},remote={1.75f,1.05f,PI};
 nav_reset_maze();room(remote,remote,100,false);nav_start(house,2.45f,1.05f,100);
 nav_return(100);memset(nav_map,0,sizeof nav_map);
 for(int y=19;y<=24;y++)for(int x=31;x<=42;x++)nav_map[64*y+x]=-10;
 nav_step(remote,100,NAV_OUTBOUND_MAX_MPS);
 test_result[77]=nav_status.lookahead_valid || nav_status.v!=0;
 /* Rejoin the known outbound passage while the distant home is disconnected.
    A later live obstruction must revoke the chosen segment. */
 nav_reset_maze();nav_start(house,2.45f,1.05f,100);
 for(int j=0;j<=15;j++){
  NavPose sample={.70f+.07f*j,1.05f,0};scan.pose=sample;
  room(sample,sample,100+100*j,false);memset(nav_map,-10,sizeof nav_map);
  nav_step(sample,100+100*j,NAV_OUTBOUND_MAX_MPS);
 }
 remote.h=0;nav_return(1700);room(remote,remote,1800,false);
 memset(nav_map,-10,sizeof nav_map);for(int y=0;y<64;y++)nav_map[y*64+20]=20;
 nav_step(remote,1800,NAV_OUTBOUND_MAX_MPS);
 test_result[78]=!nav_status.lookahead_valid || nav_status.lookahead_x>=remote.x-.12f || nav_status.v>=0;
 for(unsigned i=0;i<360;i++)scan.mm[i]=0;
 scan.tick=1900;nav_scan(&scan,false);nav_step(remote,1900,NAV_OUTBOUND_MAX_MPS);
 test_result[78]|=nav_status.v!=0 || nav_status.w!=0;
 /* A blocked exact dock point must not send the axle out of the home cell.
    Last field estimate was (0.341, 0.451), about 10 cm from its centre. */
 nav_reset_maze();nav_start(origin,2.45f,1.75f,100);nav_return(200);
 NavPose dock={.341f,.451f,1.50f};room(dock,dock,300,false);
 memset(nav_map,0,sizeof nav_map);nav_step(dock,300,NAV_OUTBOUND_MAX_MPS);
 test_result[79]=nav_status.state!=NAV_DONE || nav_status.v || nav_status.w;
 /* Stationary lidar/map composites before three Dec 9 WAIT_PATH faults.
    Both north-edge poses can rotate towards a verified inward step. The
    start with a close unclassified return must still remain stationary. */
 const NavPose edge_pose[]={{.349f,1.051f,1.182f},{2.929f,3.304f,.199f},{2.731f,3.301f,.402f}};
 const uint16_t *edge_ranges[]={edge_mm0,edge_mm1,edge_mm2};
 const char (*edge_rows[])[65]={edge_rows0,edge_rows1,edge_rows2};
 for(unsigned trial=0;trial<3;trial++){
  NavPose p=edge_pose[trial];
  nav_reset_maze();
  nav_start(p,3.15f,3.15f,100);
  NavScan recent={.pose=p,.tick=200};
  memcpy(recent.mm,edge_ranges[trial],sizeof recent.mm);
  nav_scan(&recent,false);
  for(int y=0;y<NAV_W;y++)for(int x=0;x<NAV_W;x++){
   char value=edge_rows[trial][y][x];
   nav_map[y*NAV_W+x]=value=='2'?20:value=='1'?-10:0;
  }
  nav_step(p,200,NAV_OUTBOUND_MAX_MPS);
  test_result[80+trial]=nav_status.v!=0 || (trial ? nav_status.w>=0 : nav_status.w!=0);
 }
 /* From the soft margin the same controller may creep inward, but stale
    lidar or an axle inside the hard clearance must revoke the command. */
 NavPose edge={2.73f,3.301f,-PI/2};
 nav_reset_maze();nav_start(edge,2.73f,2.45f,100);
 NavScan clear={.pose=edge,.tick=200};
 for(int a=0;a<360;a++)clear.mm[a]=1000;
 nav_scan(&clear,false);memset(nav_map,-10,sizeof nav_map);
 nav_step(edge,200,NAV_OUTBOUND_MAX_MPS);
 test_result[83]=nav_status.v<=0 || nav_status.v>.06f || nav_status.w!=0;
 nav_step(edge,380,NAV_OUTBOUND_MAX_MPS);
 test_result[83]|=nav_status.v!=0 || nav_status.w!=0;
 edge.y=3.33f;clear.pose=edge;clear.tick=500;nav_scan(&clear,false);
 memset(nav_map,-10,sizeof nav_map);nav_step(edge,500,NAV_OUTBOUND_MAX_MPS);
 test_result[83]|=nav_status.v!=0 || nav_status.w!=0;
 /* Return snapshots at 20:07 and 20:09. In the first, only the home
    centre is inflated. In the second, a foreground hit lies inside the disc. */
 for(unsigned trial=0;trial<2;trial++){
  NavPose home={.35f,trial?.35f:1.05f,PI/2};
  NavPose p=trial?(NavPose){1.025f,2.328f,1.036f}:(NavPose){.410f,1.568f,1.076f};
  nav_reset_maze();nav_start(home,3.15f,3.15f,10);nav_return(60);
  NavScan sample={.pose=p,.tick=100};
  memcpy(sample.mm,trial?return_mm1:return_mm0,sizeof sample.mm);
  nav_scan(&sample,false);
  const char (*rows)[65]=trial?return_rows1:return_rows0;
  for(int j=0;j<NAV_CELLS;j++)
   nav_map[j]=rows[j/64][j%64]=='2'?20:rows[j/64][j%64]=='1'?-10:0;
  nav_step(p,100,NAV_RETURN_MAX_MPS);
  if(trial)test_result[85]=nav_status.v!=0 || nav_status.w!=0;
  else test_result[84]=nav_status.v>=0 || !nav_status.lookahead_valid;
 }
 /* Observe both faces of one 8 mm panel at x=.70, from opposite sides. */
 nav_reset_maze();
 for(int side=0;side<2;side++){
  NavScan panel={.pose={side?1.05f:.35f,1.05f,side?PI:0}};
  float distance=.346f-LIDAR_X_M;
  for(int a=140;a<=220;a++)
   panel.mm[a]=(uint16_t)lroundf(1000*distance/cosf((180-a)*PI/180));
  for(unsigned frame=0;frame<6;frame++){
   panel.tick=100*(1+6*side+frame);nav_scan(&panel,false);
  }
 }
 int on_panel=0,adjacent=0;
 for(unsigned y=19;y<=24;y++){
  on_panel+=nav_map[y*NAV_W+17]>=8;
  adjacent+=(nav_map[y*NAV_W+16]>=8)+(nav_map[y*NAV_W+18]>=8);
 }
 test_result[86]=on_panel<4 || adjacent!=0;
 /* At rest with the destination directly behind the axle, +/- 1 degree
    of estimated yaw must not reverse the initial pivot. Then let the
    chassis respond with lag and require forward travel toward the goal. */
 NavPose uturn={1.05f,1.05f,PI/2};
 nav_reset_maze();nav_start(uturn,1.05f,.35f,100);
 float initial_yaw=0,actual_rate=0;
 for(unsigned tick=100;tick<=4500;tick+=100){
  if(tick<=500)uturn.h=PI/2+(tick%200?.015f:-.015f);
  room(uturn,uturn,tick,false);
  memset(nav_map,-10,sizeof nav_map);
  nav_step(uturn,tick,NAV_OUTBOUND_MAX_MPS);
  if(tick==100)initial_yaw=nav_status.w;
  if(tick<=500)test_result[87]|=nav_status.w*initial_yaw<=0 || nav_status.v!=0;
  actual_rate+=.35f*(nav_status.w-actual_rate);
  uturn.h+=actual_rate*.10f;
  uturn.x+=nav_status.v*.10f*cosf(uturn.h);
  uturn.y+=nav_status.v*.10f*sinf(uturn.h);
 }
 test_result[87]|=uturn.y>.90f || fabsf(uturn.x-1.05f)>.12f;
 /* A north-facing launch turns onto an east or west straight. Integrate
    a lagging yaw response and check the outgoing compass bearing. */
 for(int side=-1;side<=1;side+=2){
  NavPose start={1.75f,1.05f,PI/2};
  float yaw_rate=0,extreme=0;bool settled=false;
  nav_reset_maze();nav_start(start,start.x+side*.70f,start.y,100);
  for(unsigned tick=100;tick<=3100;tick+=100){
   room(start,start,tick,false);memset(nav_map,-10,sizeof nav_map);
   nav_step(start,tick,NAV_OUTBOUND_MAX_MPS);
   yaw_rate+=.35f*(nav_status.w-yaw_rate);
   start.h+=.10f*yaw_rate;
   start.x+=.10f*nav_status.v*cosf(start.h);
   start.y+=.10f*nav_status.v*sinf(start.h);
   float past=side>0?-start.h:start.h-PI;
   if(!settled)extreme=fmaxf(extreme,past);
   if(fabsf(past)<.025f && fabsf(yaw_rate)<.15f)settled=true;
  }
  test_result[88]|=!settled || extreme>.001f || side*(start.x-1.75f)<.15f;
 }
 for(int sign=-1;sign<=1;sign+=2){
  float duty=wheel_duty_step(sign*.5f,0,sign*.4f,sign*.2f,.10f,true);
  test_result[89]|=fabsf(duty-sign*.35f)>.001f;
  duty=wheel_duty_step(sign*.5f,sign*.8f,sign*.2f,sign*.4f,.10f,true);
  test_result[89]|=fabsf(duty-sign*.60f)>.001f;
  duty=wheel_duty_step(sign*.02f,-sign*.4f,sign*.4f,-sign*.1f,.10f,true);
  test_result[89]|=fabsf(duty)>.101f;
 }
 /* Logged +105/-105 pivot and 95 -> 190 mm/s straight departure. */
 WheelStart pivot_start={0};
 maze_start_duty(&pivot_start,100,-.105f,0,0,1);
 test_result[90]=maze_start_duty(&pivot_start,650,-.105f,0,0,1)>-.51f;
 bool pending=true;float left=.190f,right=.189f;
 sync_launch(&pending,.010f,0,&left,&right);
 test_result[91]=!pending || fabsf(left-.105f)>.0001f || fabsf(left/right-.190f/.189f)>.001f;
 left=right=.33f;sync_launch(&pending,.12f,.11f,&left,&right);
 test_result[91]|=pending || left!=.33f || right!=.33f;
 pending=true;left=.105f;right=-left;sync_launch(&pending,0,0,&left,&right);
 test_result[91]|=pending || left!=.105f || right!=-.105f;
 /* Repeated close observations establish a panel. Distant returns in
    the same directions must not wipe it; a real nearby opening can. */
 nav_reset_maze();
 NavScan fixed={.pose={.35f,1.05f,0}};
 for(int a=140;a<=220;a++)
  fixed.mm[a]=(uint16_t)lroundf(325.f/cosf((180-a)*PI/180));
 for(unsigned i=1;i<=12;i++){fixed.tick=100*i;nav_scan(&fixed,false);}
 int panel_cell=22*NAV_W+17;
 test_result[92]=nav_map[panel_cell]<8;
 for(int a=140;a<=220;a++)fixed.mm[a]=5000;
 /* Maintain enough in-range side returns for a valid scan. */
 for(int a=0;a<100;a++)fixed.mm[a]=400;
 for(unsigned i=13;i<=45;i++){fixed.tick=100*i;nav_scan(&fixed,false);}
 test_result[92]|=nav_map[panel_cell]<8;
 for(int a=140;a<=220;a++)fixed.mm[a]=800;
 for(unsigned i=46;i<=90;i++){fixed.tick=100*i;nav_scan(&fixed,false);}
 test_result[92]|=nav_map[panel_cell]>=8;
 /* Do not pivot on a sliding chassis, then allow the same turn at rest. */
 uturn=(NavPose){1.05f,1.05f,PI/2};
 nav_reset_maze();nav_start(uturn,1.05f,.35f,100);
 room(uturn,uturn,100,false);memset(nav_map,-10,sizeof nav_map);
 nav_step_measured(uturn,100,NAV_OUTBOUND_MAX_MPS,.32f);
 test_result[93]=nav_status.v!=0 || nav_status.w!=0;
 room(uturn,uturn,200,false);memset(nav_map,-10,sizeof nav_map);
 nav_step_measured(uturn,200,NAV_OUTBOUND_MAX_MPS,.015f);
 test_result[93]|=nav_status.w==0;
 /* Keep the original diagonal destination as an unknown-map launch.
    Either observed first corridor can serve this goal. */
 nav_reset_maze();launch=origin;rate=0;
 nav_start(launch,2.45f,1.75f,100);
 for(unsigned tick=100;tick<3100;tick+=100){
  room(launch,launch,tick,false);nav_step(launch,tick,NAV_OUTBOUND_MAX_MPS);
  rate+=.35f*(nav_status.w-rate);launch.h+=rate*.1f;
  launch.x+=nav_status.v*.1f*cosf(launch.h);launch.y+=nav_status.v*.1f*sinf(launch.h);
 }
 test_result[94]=hypotf(launch.x-origin.x,launch.y-origin.y)<.20f;
 test_done=0x50415353;
}
