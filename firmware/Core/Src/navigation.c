#include "navigation.h"
#include "app_config.h"
#include <math.h>
#include <string.h>
#include <stdlib.h>
#define PI 3.14159265358979323846f
#define INF 65535u
#define OCC 8
#define FREE (-2)
int8_t nav_map[NAV_CELLS];
NavStatus nav_status;
static uint16_t costs[NAV_CELLS],parents[NAV_CELLS],heap[NAV_CELLS];
static int16_t positions[NAV_CELLS];
static uint8_t blocked[NAV_CELLS/8];
static unsigned heap_size;
static int goal_cell;static bool frontier_search;
typedef struct {float x,y;} XY;
static XY previous[NAV_SCAN_POINTS],obstacles[NAV_SCAN_POINTS];
static unsigned previous_n,obstacle_n;
static NavPose scan_pose,previous_pose;
static uint32_t mission_start,return_start,last_progress,previous_tick;
static float progress_x,progress_y;
static unsigned blocked_runs;
static bool explore_only;
static bool maze_coordinates;
static float clampf(float x,float a,float b){return x<a?a:x>b?b:x;}
static float wrap(float a){while(a>PI)a-=2*PI;while(a<-PI)a+=2*PI;return a;}
static int cell(float x,float y){int a=(int)floorf((x-NAV_MIN_X)/NAV_RES),b=(int)floorf((y-NAV_MIN_Y)/NAV_RES);return a<0||b<0||a>=NAV_W||b>=NAV_W?-1:b*NAV_W+a;}
static XY center(int i){return (XY){NAV_MIN_X+(i%NAV_W+.5f)*NAV_RES,NAV_MIN_Y+(i/NAV_W+.5f)*NAV_RES};}
static bool isblocked(int i){return i<0||i>=NAV_CELLS||(blocked[i/8]&(1u<<(i%8)));}
static void inflate(void){
 memset(blocked,0,sizeof blocked);
 int r=(int)ceilf((ROBOT_RADIUS_M+NAV_MARGIN_M)/NAV_RES);
 for(int i=0;i<NAV_CELLS;i++){
  int x=i%NAV_W,y=i/NAV_W;
  if(x<r||y<r||x>=NAV_W-r||y>=NAV_W-r)blocked[i/8]|=1u<<(i%8);
  if(maze_coordinates){
   XY q=center(i);
   const float margin=ROBOT_RADIUS_M+NAV_MARGIN_M;
   if(q.x<margin||q.y<margin||q.x>3.5f-margin||q.y>3.5f-margin)
    blocked[i/8]|=1u<<(i%8);
  }
  if(nav_map[i]<OCC)continue;
  for(int dy=-r;dy<=r;dy++)for(int dx=-r;dx<=r;dx++){
   /* Include half-cell uncertainty in the conservative circular footprint. */
   if(dx*dx+dy*dy>(r*r))continue;
   int xx=x+dx,yy=y+dy;if(xx<0||xx>=NAV_W||yy<0||yy>=NAV_W)continue;
   int j=yy*NAV_W+xx;blocked[j/8]|=1u<<(j%8);
  }
 }
}
static unsigned goal_distance(int i){return abs(i%NAV_W-goal_cell%NAV_W)+abs(i/NAV_W-goal_cell/NAV_W);}
static unsigned score(int i){return costs[i]+(frontier_search?0:goal_distance(i));}
static void swapheap(unsigned a,unsigned b){uint16_t t=heap[a];heap[a]=heap[b];heap[b]=t;positions[heap[a]]=(int16_t)a;positions[heap[b]]=(int16_t)b;}
static void up(unsigned p){while(p){unsigned q=(p-1)/2;if(score(heap[q])<=score(heap[p]))break;swapheap(p,q);p=q;}}
static void push(int i){if(positions[i]>=0){up((unsigned)positions[i]);return;}positions[i]=(int16_t)heap_size;heap[heap_size++]=(uint16_t)i;up(heap_size-1);}
static int pop(void){int i=heap[0];positions[i]=-2;if(--heap_size){heap[0]=heap[heap_size];positions[heap[0]]=0;unsigned p=0;for(;;){unsigned c=2*p+1;if(c>=heap_size)break;if(c+1<heap_size&&score(heap[c+1])<score(heap[c]))c++;if(score(heap[p])<=score(heap[c]))break;swapheap(p,c);p=c;}}return i;}
static bool frontier(int i){
 int x=i%NAV_W,y=i/NAV_W;
 if(x<1||y<1||x>=NAV_W-1||y>=NAV_W-1||nav_map[i]>FREE)return false;
 int next[4]={i-1,i+1,i-NAV_W,i+NAV_W};
 for(unsigned k=0;k<4;k++)if(!isblocked(next[k])&&nav_map[next[k]]==0)return true;
 return false;
}
static bool linefree(int a,int b){
 int x=a%NAV_W,y=a/NAV_W,ex=b%NAV_W,ey=b/NAV_W,dx=abs(ex-x),dy=-abs(ey-y),sx=x<ex?1:-1,sy=y<ey?1:-1,e=dx+dy;
 for(;;){int i=y*NAV_W+x;if(isblocked(i)||nav_map[i]>FREE)return false;if(x==ex&&y==ey)return true;int e2=2*e;if(e2>=dy){e+=dy;x+=sx;}if(e2<=dx){e+=dx;y+=sy;}}
}
bool nav_plan(NavPose p,float gx,float gy,bool search_frontier,float *wx,float *wy){
 int start=cell(p.x,p.y);goal_cell=cell(gx,gy);frontier_search=search_frontier;
 nav_status.plan_count++;nav_status.path_cells=0;inflate();
 if(start<0||goal_cell<0||isblocked(start)||nav_map[start]>FREE)return false;
 if(!search_frontier&&(isblocked(goal_cell)||nav_map[goal_cell]>FREE))return false;
 for(int i=0;i<NAV_CELLS;i++){costs[i]=INF;parents[i]=INF;positions[i]=-1;}
 heap_size=0;costs[start]=0;push(start);int found=-1;unsigned count=0,best_frontier=INF;
 int approach=-1;
 unsigned start_distance=goal_distance(start),best_distance=start_distance;
 while(heap_size&&count<NAV_CELLS){
  int i=pop();count++;
  if(search_frontier&&maze_coordinates&&!explore_only){
   unsigned remaining=goal_distance(i);
   if(remaining+3<=start_distance&&remaining<best_distance){
    best_distance=remaining;approach=i;
   }
  }
  if(!search_frontier&&i==goal_cell){found=i;break;}
  if(search_frontier&&costs[i]>=2&&frontier(i)){
   if(!maze_coordinates||explore_only){found=i;break;}
   unsigned remaining=goal_distance(i);
   unsigned rank=costs[i]+2*remaining;
   if(rank<best_frontier){best_frontier=rank;found=i;}
  }
  int x=i%NAV_W,y=i/NAV_W;int next[4]={x?i-1:-1,x<NAV_W-1?i+1:-1,y?i-NAV_W:-1,y<NAV_W-1?i+NAV_W:-1};
  for(unsigned k=0;k<4;k++){int j=next[k];if(isblocked(j)||nav_map[j]>FREE||positions[j]==-2)continue;uint16_t c=costs[i]+1;if(c<costs[j]){costs[j]=c;parents[j]=(uint16_t)i;push(j);}}
 }
 /* A wall margin can separate every reachable cell from the unknown cells.
    Advance only along a known clear path, and only for measurable progress. */
 if(found<0)found=approach;
 nav_status.expanded=count;if(found<0)return false;
 XY end=center(found);nav_status.goal_x=end.x;nav_status.goal_y=end.y;nav_status.path_cells=costs[found];
 if(found==start){*wx=gx;*wy=gy;return true;}
 int chosen=-1,i=found;
 for(unsigned k=0;k<NAV_CELLS&&i!=start;k++){
  XY q=center(i);if(hypotf(q.x-p.x,q.y-p.y)<=.35f&&linefree(start,i)){chosen=i;break;}
  if(parents[i]==INF)return false;
  i=parents[i];
 }
 if(chosen<0)return false;
 XY q=center(chosen);*wx=q.x;*wy=q.y;return true;
}
static void evidence(int i,int delta){if(i>=0&&i<NAV_CELLS)nav_map[i]=(int8_t)clampf(nav_map[i]+delta,-40,40);}
static void ray(float x0,float y0,float x1,float y1,bool hit){
 int a=cell(x0,y0),b=cell(x1,y1);if(a<0)return;
 /* Clip to map bounds, without inventing a wall at the map boundary. */
 if(b<0){float vx=x1-x0,vy=y1-y0,t=1;
  if(vx>0)t=fminf(t,(NAV_MIN_X+NAV_W*NAV_RES-.001f-x0)/vx);else if(vx<0)t=fminf(t,(NAV_MIN_X+.001f-x0)/vx);
  if(vy>0)t=fminf(t,(NAV_MIN_Y+NAV_W*NAV_RES-.001f-y0)/vy);else if(vy<0)t=fminf(t,(NAV_MIN_Y+.001f-y0)/vy);
  b=cell(x0+t*vx,y0+t*vy);hit=false;if(b<0)return;
 }
 int x=a%NAV_W,y=a/NAV_W,ex=b%NAV_W,ey=b/NAV_W,dx=abs(ex-x),dy=-abs(ey-y),sx=x<ex?1:-1,sy=y<ey?1:-1,e=dx+dy;
 for(;;){int i=y*NAV_W+x;if(x==ex&&y==ey){evidence(i,hit?6:-2);break;}evidence(i,-2);int e2=2*e;if(e2>=dy){e+=dy;x+=sx;}if(e2<=dx){e+=dx;y+=sy;}}
}
static XY world(XY q,NavPose p){float c=cosf(p.h),s=sinf(p.h);return (XY){p.x+c*q.x-s*q.y,p.y+s*q.x+c*q.y};}
void nav_scan(const NavScan *scan,bool refine_pose){
 XY body[NAV_SCAN_POINTS],trans[NAV_SCAN_POINTS];unsigned n=0;
 NavPose p=scan->pose;nav_status.correction_valid=0;
 for(unsigned a=0;a<360;a+=4){float d=scan->mm[a]*.001f;if(d<.08f||d>LIDAR_MAX_M)continue;
  float h=LIDAR_YAW_RAD+LIDAR_ANGLE_SIGN*a*PI/180;
  XY q={LIDAR_X_M+d*cosf(h),LIDAR_Y_M+d*sinf(h)};
  /* In axle coordinates the measured deck spans -130..80 mm forward
     and +/-100 mm sideways. Only mask the ellipse inside that footprint. */
  float longitudinal=(q.x+.025f)/.105f, lateral=q.y/.100f;
  if(longitudinal*longitudinal+lateral*lateral<=1.0f)continue;
  body[n++]=q;
 }
 if(n<18){if(refine_pose)nav_status.icp_rejected++;obstacle_n=0;return;}
 obstacle_n=n;memcpy(obstacles,body,n*sizeof(XY));scan_pose=p;
 float totalx=0,totaly=0,totalh=0,rms=1;bool accepted=false;
 if(refine_pose&&previous_n>=18&&scan->tick-previous_tick<(maze_coordinates?1500u:600u)&&hypotf(p.x-previous_pose.x,p.y-previous_pose.y)<.25f){
  for(unsigned k=0;k<n;k++)trans[k]=world(body[k],p);
  for(unsigned iteration=0;iteration<6;iteration++){
   float ax=0,ay=0,bx=0,by=0;unsigned pairs=0;int match[NAV_SCAN_POINTS];float err=0;
   for(unsigned i=0;i<n;i++){float best=.20f*.20f;int index=-1;for(unsigned j=0;j<previous_n;j++){float dx=trans[i].x-previous[j].x,dy=trans[i].y-previous[j].y,d=dx*dx+dy*dy;if(d<best){best=d;index=(int)j;}}match[i]=index;if(index>=0){ax+=trans[i].x;ay+=trans[i].y;bx+=previous[index].x;by+=previous[index].y;err+=best;pairs++;}}
   if(pairs<18||pairs<n/2){accepted=false;break;}
   ax/=pairs;ay/=pairs;bx/=pairs;by/=pairs;
   float dot=0,cross=0,spread=0;
   for(unsigned i=0;i<n;i++)if(match[i]>=0){XY q=previous[match[i]];float x=trans[i].x-ax,y=trans[i].y-ay,u=q.x-bx,v=q.y-by;dot+=x*u+y*v;cross+=x*v-y*u;spread+=x*x+y*y;}
   if(spread/pairs<.02f){accepted=false;break;}
   float h=atan2f(cross,dot),c=cosf(h),s=sinf(h),tx=bx-c*ax+s*ay,ty=by-s*ax-c*ay;
   NavPose np={c*p.x-s*p.y+tx,s*p.x+c*p.y+ty,wrap(p.h+h)};
   totalx=np.x-scan->pose.x;totaly=np.y-scan->pose.y;totalh=wrap(np.h-scan->pose.h);
   if(hypotf(totalx,totaly)>.10f||fabsf(totalh)>.15f){accepted=false;break;}
   p=np;for(unsigned i=0;i<n;i++){XY q=trans[i];trans[i]=(XY){c*q.x-s*q.y+tx,s*q.x+c*q.y+ty};}
   rms=sqrtf(err/pairs);accepted=rms<.07f;
   if(hypotf(tx,ty)<.0005f&&fabsf(h)<.0005f)break;
  }
 }
 if(accepted){
  if(maze_coordinates){
   /* A local scan match is a relative measurement. Fuse a bounded fraction
      against the fixed reference, especially for heading observed by the IMU. */
   p.x=scan->pose.x+.35f*(p.x-scan->pose.x);
   p.y=scan->pose.y+.35f*(p.y-scan->pose.y);
   p.h=wrap(scan->pose.h+.15f*wrap(p.h-scan->pose.h));
  }
  nav_status.icp_ok++;nav_status.correction_valid=1;nav_status.correction_x=p.x-scan->pose.x;nav_status.correction_y=p.y-scan->pose.y;nav_status.correction_h=wrap(p.h-scan->pose.h);}
 else{p=scan->pose;if(refine_pose)nav_status.icp_rejected++;}
 nav_status.icp_rms=rms;scan_pose=p;
 XY origin=world((XY){LIDAR_X_M,LIDAR_Y_M},p);
 bool new_reference=!maze_coordinates||!previous_n||scan->tick-previous_tick>=1000||
                    hypotf(p.x-previous_pose.x,p.y-previous_pose.y)>=.15f||
                    fabsf(wrap(p.h-previous_pose.h))>=.30f;
 for(unsigned i=0;i<n;i++){XY q=world(body[i],p);ray(origin.x,origin.y,q.x,q.y,true);obstacles[i]=q;}
 if(new_reference){memcpy(previous,obstacles,n*sizeof(XY));previous_n=n;previous_pose=p;previous_tick=scan->tick;}
 /* Robot has physically occupied this center, but never erase nearby walls. */
 evidence(cell(p.x,p.y),-4);
 nav_status.scan_tick=scan->tick;nav_status.scans++;nav_status.revision++;
 unsigned known=0,occ=0;for(int i=0;i<NAV_CELLS;i++){known+=nav_map[i]!=0;occ+=nav_map[i]>=OCC;}nav_status.known=(uint16_t)known;nav_status.occupied=(uint16_t)occ;
}
bool nav_active(void){return nav_status.state==NAV_EXPLORE||nav_status.state==NAV_TO_EXIT||nav_status.state==NAV_RETURN;}
void nav_reset(void){memset(nav_map,0,sizeof nav_map);memset(&nav_status,0,sizeof nav_status);previous_n=obstacle_n=0;blocked_runs=0;maze_coordinates=false;}
void nav_reset_maze(void){nav_reset();maze_coordinates=true;}
bool nav_start(NavPose p,float x,float y,uint32_t tick){
 if(!isfinite(x)||!isfinite(y)||cell(x,y)<0||cell(p.x,p.y)<0||nav_active())return false;
 nav_status.home_x=p.x;nav_status.home_y=p.y;nav_status.exit_x=x;nav_status.exit_y=y;nav_status.state=NAV_EXPLORE;
 explore_only=false;mission_start=last_progress=tick;progress_x=p.x;progress_y=p.y;nav_status.exit_ms=nav_status.return_ms=0;blocked_runs=0;return true;
}
bool nav_explore(NavPose p,uint32_t tick){
 if(!nav_start(p,p.x,p.y,tick))return false;
 explore_only=true;return true;
}
bool nav_return(uint32_t tick){
 if(nav_status.state==NAV_IDLE||nav_status.state==NAV_DONE)return false;
 if(nav_status.state==NAV_RETURN)return true;
 if(explore_only&&nav_status.state==NAV_EXPLORE)nav_status.exit_ms=tick-mission_start;
 nav_status.state=NAV_RETURN;return_start=last_progress=tick;progress_x=scan_pose.x;progress_y=scan_pose.y;blocked_runs=0;return true;}
void nav_stop(void){nav_status.v=nav_status.w=0;if(nav_active()||nav_status.state==NAV_AT_EXIT)nav_status.state=NAV_STOPPED;}
static bool candidate(NavPose p,float v,float w,float *clearance){
 float x=p.x,y=p.y,h=p.h,minclear=4;
 /* Circular swept footprint, plus speed-dependent braking distance. */
 float radius=ROBOT_RADIUS_M+NAV_MARGIN_M+v*v/(2*NAV_BRAKE_MPS2);
 for(unsigned step=0;step<12;step++){
  x+=v*cosf(h+w*.05f)*.1f;y+=v*sinf(h+w*.05f)*.1f;h+=w*.1f;
  int i=cell(x,y);if(isblocked(i)||nav_map[i]>FREE)return false;
  for(unsigned k=0;k<obstacle_n;k++){XY q=obstacles[k];float dx=q.x-x,dy=q.y-y,d=dx*dx+dy*dy;if(d<radius*radius)return false;if(d<minclear)minclear=d;}
 }
 *clearance=sqrtf(minclear);return true;
}
void nav_step(NavPose p,uint32_t tick,float limit){
 nav_status.v=nav_status.w=0;
 if(nav_status.state==NAV_AT_EXIT){if(tick-mission_start-nav_status.exit_ms>=1000)nav_return(tick);else return;}
 if(!nav_active())return;
 if(tick-nav_status.scan_tick>350||obstacle_n<18)return;
 bool returning=nav_status.state==NAV_RETURN;float gx=returning?nav_status.home_x:nav_status.exit_x,gy=returning?nav_status.home_y:nav_status.exit_y;
 bool seeking_frontier=explore_only&&!returning;
 if(!seeking_frontier&&hypotf(gx-p.x,gy-p.y)<.12f){
  if(returning){nav_status.return_ms=tick-return_start;nav_status.state=NAV_DONE;}
  else{nav_status.exit_ms=tick-mission_start;nav_status.state=NAV_AT_EXIT;}return;
 }
 if(tick-(returning?return_start:mission_start)>120000){nav_status.state=NAV_BLOCKED;return;}
 float wx=0,wy=0;bool ok=nav_plan(p,gx,gy,seeking_frontier,&wx,&wy);
 if(!ok&&!returning&&!seeking_frontier){ok=nav_plan(p,gx,gy,true,&wx,&wy);nav_status.state=NAV_EXPLORE;}
 else if(ok&&!returning&&!seeking_frontier)nav_status.state=NAV_TO_EXIT;
 if(!ok){if(++blocked_runs>=30)nav_status.state=NAV_BLOCKED;return;}blocked_runs=0;
 if(hypotf(p.x-progress_x,p.y-progress_y)>.05f){last_progress=tick;progress_x=p.x;progress_y=p.y;}
 nav_status.stuck_ms=tick-last_progress;if(nav_status.stuck_ms>15000){nav_status.state=NAV_BLOCKED;return;}
 float error=wrap(atan2f(wy-p.y,wx-p.x)-p.h),best=-1e9f;
 limit=clampf(limit,0,MAX_SPEED_MPS);
 for(unsigned vi=0;vi<3;vi++)for(int wi=-4;wi<=4;wi++){
  float v=vi*limit*.5f,w=wi*MAX_OMEGA_RADPS/4,clear=0;
  if(fabsf(error)>.55f&&v>0)continue;
  if(!candidate(p,v,w,&clear))continue;
  float remaining=fabsf(wrap(error-w*.6f));float quality=2*v-1.2f*remaining+.05f*fminf(clear,1.0f)-.02f*fabsf(w);
  if(quality>best){best=quality;nav_status.v=v;nav_status.w=w;}
 }
}
uint32_t nav_selftest(void){
 uint32_t result=0;nav_reset();NavPose p={0,0,0};float x,y;
 if(nav_plan(p,1,1,false,&x,&y))result|=1; /* Unknown is not free. */
 memset(nav_map,-10,sizeof nav_map);
 if(!nav_plan(p,1,1,false,&x,&y)||nav_status.path_cells==0)result|=2;
 int wallx=cell(.5f,0)%NAV_W;for(int j=0;j<NAV_W;j++)nav_map[j*NAV_W+wallx]=30;
 if(nav_plan(p,1,0,false,&x,&y))result|=4;
 if(nav_plan(p,100,0,false,&x,&y))result|=8;
 if(nav_start(p,NAN,0,0))result|=16;
 nav_reset();return result;
}
