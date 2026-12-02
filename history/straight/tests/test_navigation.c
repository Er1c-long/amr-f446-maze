#include "navigation.h"
#include "app_config.h"
#include "pose_motion.h"
#include <math.h>
#include <string.h>
#define PI 3.14159265358979323846f
volatile uint32_t test_result[29];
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
 test_result[7]=!isfinite(nav_status.v)||!isfinite(nav_status.w)||fabsf(nav_status.w)>MAX_OMEGA_RADPS+.01f;
 nav_stop();test_result[8]=nav_active()||nav_status.v!=0||nav_status.w!=0;
 /* Return is actual navigation to home, not a pose reset. */
 nav_return(500);room((NavPose){.5f,.5f,0},(NavPose){.5f,.5f,0},600,true);
 nav_step((NavPose){.5f,.5f,0},600,.1f);test_result[9]=nav_status.state!=NAV_RETURN;
 nav_step((NavPose){0,0,0},650,.1f);test_result[10]=nav_status.state!=NAV_DONE||nav_status.return_ms!=150;
 /* Complete mission state transition including automatic return trigger. */
 nav_reset();room((NavPose){0,0,0},(NavPose){0,0,0},100,true);nav_start((NavPose){0,0,0},1,0,100);
 room((NavPose){1,0,0},(NavPose){1,0,0},200,true);nav_step((NavPose){1,0,0},200,.1f);
 test_result[11]=nav_status.state!=NAV_AT_EXIT||nav_status.exit_ms!=100;
 room((NavPose){1,0,0},(NavPose){1,0,0},1300,true);nav_step((NavPose){1,0,0},1300,.1f);
 test_result[12]=nav_status.state!=NAV_RETURN;
 nav_step((NavPose){0,0,0},1350,.1f);test_result[13]=nav_status.state!=NAV_DONE;
 /* A failed scan must not refresh data age. */
 uint32_t age=nav_status.scan_tick;memset(&scan,0,sizeof scan);scan.tick=1500;nav_scan(&scan,true);
 test_result[14]=nav_status.scan_tick!=age;
 /* Map extent rejection and dynamic obstacle invalidation. */
 float wx,wy;memset(nav_map,-10,sizeof nav_map);
 test_result[15]=nav_plan((NavPose){-1,0,0},0,0,false,&wx,&wy);
 test_result[16]=!nav_plan((NavPose){0,0,0},2,2,false,&wx,&wy);
 int obstacle=(int)((.0f-NAV_MIN_Y)/NAV_RES)*NAV_W+(int)((.0f-NAV_MIN_X)/NAV_RES);nav_map[obstacle]=30;
 test_result[17]=nav_plan((NavPose){0,0,0},2,2,false,&wx,&wy);
 /* A clear straight corridor permits full cruise in both mission directions. */
 NavPose start={0,0,0},turnaround={1,0,PI};
 nav_reset();room(start,start,100,true);memset(nav_map,-10,sizeof nav_map);
 nav_start(start,1,0,100);nav_step(start,100,MAX_SPEED_MPS);
 test_result[18]=fabsf(nav_status.v-.28f)>.0001f;
 nav_return(200);room(turnaround,turnaround,200,true);memset(nav_map,-10,sizeof nav_map);
 nav_step(turnaround,200,MAX_SPEED_MPS);
 test_result[19]=fabsf(nav_status.v-.28f)>.0001f;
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
 test_done=0x50415353;
}
