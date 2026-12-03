#include "navigation.h"
#include "app_config.h"
#include <math.h>
#include <assert.h>
#include <string.h>
static float target_speed(float front_m){
 NavPose p={.385f,.385f,0};
 NavScan s={.pose=p};
 nav_reset_maze();
 for(unsigned a=0;a<360;a+=4){
  float h=LIDAR_YAW_RAD+LIDAR_ANGLE_SIGN*a*.01745329252f;
  float t=.35f/fmaxf(.000001f,fabsf(sinf(h)));
  float end=(cosf(h)>0?front_m:.35f)/fmaxf(.000001f,fabsf(cosf(h)));
  s.mm[a]=(unsigned)(1000*fminf(t,end));
 }
 for(int i=1;i<=10;i++){s.tick=100*i;nav_scan(&s,false);}
 nav_start(p,.525f,.385f,s.tick);nav_step(p,s.tick,.28f);
 return nav_status.v;
}
int main(void){
 assert(fabsf(target_speed(.366f)-.07f)<.0001f);
 assert(target_speed(.150f)==0);
 assert(target_speed(.55f)>=.14f);
 return 0;
}
