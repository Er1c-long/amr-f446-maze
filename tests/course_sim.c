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
static float ray(float x,float y,float u,float v){
 float nearest=5;
 for(unsigned i=0;i<sizeof walls/sizeof *walls;i++){
  Wall s=walls[i];float dx=(s.x2-s.x1)*.7f,dy=(s.y2-s.y1)*.7f;
  float denom=u*dy-v*dx;if(fabsf(denom)<1e-6f)continue;
  float ax=.7f*s.x1-x,ay=.7f*s.y1-y;
  float t=(ax*dy-ay*dx)/denom,k=(ax*v-ay*u)/denom;
  if(k>=0&&k<=1&&t>0&&t<nearest)nearest=t;
 }
 return nearest;
}
static float clearance(NavPose p){
 float m=10;
 for(unsigned i=0;i<sizeof walls/sizeof *walls;i++){
  Wall s=walls[i];float x=fmaxf(s.x1*.7f,fminf(p.x,s.x2*.7f));
  float y=fmaxf(s.y1*.7f,fminf(p.y,s.y2*.7f));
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
  for(unsigned a=0;a<360;a+=4){
   float h=p.h+LIDAR_YAW_RAD+LIDAR_ANGLE_SIGN*a*.01745329252f;
   float r=ray(x,y,cosf(h),sinf(h));
   scan.mm[a]=r<=LIDAR_MAX_M?(unsigned)(1000*r):0;
  }
  nav_scan(&scan,false); /* Supply ideal ground-truth pose and calibrated ranges. */
  if(tick==1500&&!nav_start(p,gx,gy,tick))return 2;
  nav_step(p,tick,NAV_OUTBOUND_MAX_MPS);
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
