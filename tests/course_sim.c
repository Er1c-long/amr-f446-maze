/* Host-only course regression. Coordinates below are wall endpoints in 0.70 m units. */
#include "navigation.h"
#include "app_config.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
typedef struct { int x1,y1,x2,y2; } Wall;
static Wall walls[]={
 {0,0,5,0},{5,0,5,5},{0,5,5,5},{0,0,0,5},
 {1,4,1,5},{1,1,1,3},{1,1,2,1},{2,2,2,4},{2,4,4,4},
 {3,3,3,4},{2,2,4,2},{4,2,4,3},{3,1,4,1},{4,0,4,1}
};
/* Flat-ended panels, with the specified thickness perpendicular to the edge. */
static void panel(Wall s,float *left,float *right,float *bottom,float *top){
 float hx=s.x1==s.x2?.5f*MAZE_WALL_THICKNESS_M:0;
 float hy=s.y1==s.y2?.5f*MAZE_WALL_THICKNESS_M:0;
 *left=fminf(s.x1,s.x2)*.7f-hx;*right=fmaxf(s.x1,s.x2)*.7f+hx;
 *bottom=fminf(s.y1,s.y2)*.7f-hy;*top=fmaxf(s.y1,s.y2)*.7f+hy;
}
static bool clip_axis(float p,float d,float low,float high,float *entry,float *exit){
 if(fabsf(d)<1e-6f)return p>=low&&p<=high;
 float a=(low-p)/d,b=(high-p)/d;
 *entry=fmaxf(*entry,fminf(a,b));*exit=fminf(*exit,fmaxf(a,b));
 return *entry<=*exit;
}
static float ray(float x,float y,float u,float v){
 float nearest=5;
 for(unsigned i=0;i<sizeof walls/sizeof *walls;i++){
  float left,right,bottom,top,entry=0,exit=nearest;
  panel(walls[i],&left,&right,&bottom,&top);
  if(clip_axis(x,u,left,right,&entry,&exit)&&clip_axis(y,v,bottom,top,&entry,&exit))
   nearest=entry;
 }
 return nearest;
}
static float clearance(NavPose p){
 float m=10;
 for(unsigned i=0;i<sizeof walls/sizeof *walls;i++){
  float left,right,bottom,top;
  panel(walls[i],&left,&right,&bottom,&top);
  float x=fmaxf(left,fminf(p.x,right));
  float y=fmaxf(bottom,fminf(p.y,top));
  m=fminf(m,hypotf(x-p.x,y-p.y));
 }
 return m;
}
int main(int argc,char **argv){
 /* Field log 194902: the rolling map showed an east opening one row
    earlier than the handout. Change only those two segments in this fixture. */
 if(argc<5)return 2;
 bool field_corner=false,drive_lag=false;
 for(int i=5;i<argc;i++){
  if(strcmp(argv[i],"field-corner")==0)field_corner=true;
  else if(strcmp(argv[i],"drive-lag")==0)drive_lag=true;
  else return 2;
 }
 if(field_corner){
  walls[4]=(Wall){1,3,1,4};
  walls[5]=(Wall){1,1,1,2};
 }
 bool crossed_opening=false;
 NavPose p={(atoi(argv[1])+.5f)*.7f,(atoi(argv[2])+.5f)*.7f,1.57079633f};
 float gx=(atoi(argv[3])+.5f)*.7f,gy=(atoi(argv[4])+.5f)*.7f;
 NavScan scan={0};nav_reset_maze();
 float min_clear=clearance(p),actual_v=0,actual_w=0;
 for(unsigned tick=100;tick<=245000;tick+=100){
  scan.tick=tick;scan.pose=p;
  float x=p.x+.025f*cosf(p.h),y=p.y+.025f*sinf(p.h);
  for(unsigned a=0;a<360;a++){
   float h=p.h+LIDAR_YAW_RAD+LIDAR_ANGLE_SIGN*a*.01745329252f;
   float r=ray(x,y,cosf(h),sinf(h));
   scan.mm[a]=r<=LIDAR_MAX_M?(unsigned)(1000*r):0;
  }
  nav_scan(&scan,false); /* Supply ideal ground-truth pose and calibrated ranges. */
  if(tick==1500&&!nav_start(p,gx,gy,tick))return 2;
  nav_exit_handoff(tick,actual_v-.5f*WHEEL_BASE_M*actual_w,actual_v+.5f*WHEEL_BASE_M*actual_w);
  nav_step_measured(p,tick,NAV_OUTBOUND_MAX_MPS,actual_v);
  if(drive_lag){
   /* Sensitivity model, not a measured drivetrain calibration. */
   bool accelerating=actual_v*nav_status.v>=0 && fabsf(nav_status.v)>fabsf(actual_v);
   float dv=accelerating?.06f:.1f*NAV_BRAKE_MPS2;
   actual_v+=fmaxf(-dv,fminf(dv,nav_status.v-actual_v));
   actual_w+=fmaxf(-.30f,fminf(.30f,nav_status.w-actual_w));
  }else{
   actual_v=nav_status.v;actual_w=nav_status.w;
  }
  float dh=.1f*actual_w;
  p.x+=.1f*actual_v*cosf(p.h+.5f*dh);p.y+=.1f*actual_v*sinf(p.h+.5f*dh);
  p.h=remainderf(p.h+dh,6.28318531f);
  min_clear=fminf(min_clear,clearance(p));
  if(field_corner && !crossed_opening){
   if(p.x>=.70f)crossed_opening=p.y>1.40f && p.y<2.10f;
   if(p.y>=2.10f){
    puts("missed observed east opening");return 1;
   }
  }
  if(nav_status.state==NAV_DONE||nav_status.state==NAV_BLOCKED||min_clear<ROBOT_RADIUS_M){
   printf("state=%u t=%.1f x=%.3f y=%.3f min_axle_wall_m=%.3f exit_ms=%u return_ms=%u\n",
          (unsigned)nav_status.state,tick*.001,p.x,p.y,min_clear,(unsigned)nav_status.exit_ms,(unsigned)nav_status.return_ms);
   return nav_status.state==NAV_DONE&&min_clear>=ROBOT_RADIUS_M&&(!field_corner||crossed_opening)?0:1;
  }
 }
 puts("simulation timeout");return 1;
}
