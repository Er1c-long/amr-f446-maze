#include "navigation.h"
#include "course_route.h"
#include "app_config.h"
#include "lidar_footprint.h"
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
static uint8_t scan_hits[NAV_CELLS/8];
static uint8_t near_wall[NAV_CELLS/8];
static unsigned heap_size;
static int goal_cell;static bool frontier_search;
#define EXIT_TOL_M .12f
/* Normal command changes per 100 ms planning cycle. */
#define SPEED_RISE_STEP .095f
#define SPEED_FALL_STEP .06f
#define YAW_STEP .48f
typedef struct {float x,y;} XY;
static XY previous[NAV_SCAN_POINTS],obstacles[NAV_SCAN_POINTS];
static unsigned previous_n,obstacle_n;
static NavPose scan_pose,previous_pose;
static uint32_t mission_start,return_start,last_progress,previous_tick;
static float progress_x,progress_y;
static unsigned blocked_runs;
static bool explore_only;
static bool maze_coordinates;
static uint8_t course_cells[25];
static unsigned course_count;
static bool had_mapped_route,departure_turn;
static uint32_t path_wait_since;
static float probe_heading;
static float clampf(float x,float a,float b){return x<a?a:x>b?b:x;}
static float wrap(float a){while(a>PI)a-=2*PI;while(a<-PI)a+=2*PI;return a;}
static int cell(float x,float y){int a=(int)floorf((x-NAV_MIN_X)/NAV_RES),b=(int)floorf((y-NAV_MIN_Y)/NAV_RES);return a<0||b<0||a>=NAV_W||b>=NAV_W?-1:b*NAV_W+a;}
static XY center(int i){return (XY){NAV_MIN_X+(i%NAV_W+.5f)*NAV_RES,NAV_MIN_Y+(i/NAV_W+.5f)*NAV_RES};}
static bool isblocked(int i){return i<0||i>=NAV_CELLS||(blocked[i/8]&(1u<<(i%8)));}
static void inflate(void){
 memset(blocked,0,sizeof blocked);memset(near_wall,0,sizeof near_wall);
 int r=(int)ceilf((ROBOT_RADIUS_M+NAV_MARGIN_M)/NAV_RES);
 for(int i=0;i<NAV_CELLS;i++){
  int x=i%NAV_W,y=i/NAV_W;
  if(x<r||y<r||x>=NAV_W-r||y>=NAV_W-r)blocked[i/8]|=1u<<(i%8);
  if(maze_coordinates){
   XY q=center(i);
   const float margin=ROBOT_RADIUS_M+NAV_MARGIN_M+.5f*MAZE_WALL_THICKNESS_M;
   if(q.x<margin||q.y<margin||q.x>3.5f-margin||q.y>3.5f-margin)
    blocked[i/8]|=1u<<(i%8);
  }
  if(nav_map[i]<OCC)continue;
  for(int dy=-r-1;dy<=r+1;dy++)for(int dx=-r-1;dx<=r+1;dx++){
   /* Include half-cell uncertainty in the conservative circular footprint. */
   if(dx*dx+dy*dy>(r+1)*(r+1))continue;
   int xx=x+dx,yy=y+dy;if(xx<0||xx>=NAV_W||yy<0||yy>=NAV_W)continue;
   int j=yy*NAV_W+xx;near_wall[j/8]|=1u<<(j%8);
   if(dx*dx+dy*dy<=r*r)blocked[j/8]|=1u<<(j%8);
  }
 }
}
static unsigned goal_distance(int i){return abs(i%NAV_W-goal_cell%NAV_W)+abs(i/NAV_W-goal_cell/NAV_W);}
static bool diagonal_route;
static bool traversable(int i){return !isblocked(i) && nav_map[i]<=FREE;}
static unsigned score(int i){
 if(frontier_search)return costs[i];
 if(diagonal_route){
  int dx=abs(i%NAV_W-goal_cell%NAV_W),dy=abs(i/NAV_W-goal_cell/NAV_W);
  /* Any accepted arrival cell is within three axial steps of the goal. */
  int h=10*(dx+dy)-6*(dx<dy?dx:dy)-30;
  return costs[i]+(h>0?h:0);
 }
 return costs[i]+goal_distance(i);
}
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
/* Steering starts at the measured axle, which may lie at a cell corner. */
static bool sight(NavPose p,XY target,bool comfort){
 int i=cell(p.x,p.y),end=cell(target.x,target.y);
 if(i<0||end<0)return false;
 float dx=target.x-p.x,dy=target.y-p.y;
 int sx=dx>=0?1:-1,sy=dy>=0?1:-1;
 XY c=center(i);
 float tx=dx?(c.x+sx*.5f*NAV_RES-p.x)/dx:INFINITY;
 float ty=dy?(c.y+sy*.5f*NAV_RES-p.y)/dy:INFINITY;
 float stepx=dx?NAV_RES/fabsf(dx):INFINITY,stepy=dy?NAV_RES/fabsf(dy):INFINITY;
 for(int n=0;n<2*NAV_W;n++){
  if(isblocked(i)||nav_map[i]>FREE||(comfort&&(near_wall[i/8]&(1u<<(i%8)))))return false;
  if(i==end)return true;
  if(i%NAV_W!=end%NAV_W && i/NAV_W!=end/NAV_W && fabsf(tx-ty)<1e-5f){
   if(!traversable(i+sx)||!traversable(i+sy*NAV_W))return false;
  }
  if(i/NAV_W==end/NAV_W || (i%NAV_W!=end%NAV_W && tx<ty)){i+=sx;tx+=stepx;}
  else {i+=sy*NAV_W;ty+=stepy;}
 }
 return false;
}
/* At a course-cell handoff, compare the measured doorway with the layout.
   Unknown space keeps the layout prior. Opening a nominal wall requires a
   known, inflated-clear path across the entire centre-to-centre segment. */
static bool measured_course_edge(int a,int b){
 if(a<0 || a>=25 || b<0 || b>=25 || course_distance(a,b)!=1)return false;
 float ax=course_axis(a%5),ay=course_axis(a/5);
 float bx=course_axis(b%5),by=course_axis(b/5);
 int crossing=cell(.5f*(ax+bx),.5f*(ay+by));
 if(isblocked(crossing))return false;
 return course_edge(a,b) || sight((NavPose){ax,ay,0},(XY){bx,by},false);
}
static void begin_course_leg(NavPose p,float x,float y){
 course_count=0;had_mapped_route=false;
 int destination=course_id(x,y);
 if(!maze_coordinates || destination<0)return;
 if(fabsf(x-course_axis(destination%5))>.025f ||
    fabsf(y-course_axis(destination/5))>.025f)return;
 inflate();
 course_count=course_path_with_edges(course_id(p.x,p.y),destination,p.h,course_cells,measured_course_edge);
}
typedef enum { PLAN_WAYPOINT, PLAN_FRONTIER, PLAN_DESTINATION, PLAN_OPENING } PlanMode;
static bool plan_on_map(NavPose p,float gx,float gy,PlanMode mode,float *wx,float *wy){
 bool search_frontier=mode==PLAN_FRONTIER,preview=mode==PLAN_OPENING;
 bool exit_region=mode==PLAN_DESTINATION || preview;
 int start=cell(p.x,p.y);goal_cell=cell(gx,gy);frontier_search=search_frontier;
 /* An accepted exit cell centre can differ by at most three Manhattan steps. */
 diagonal_route=exit_region;
 nav_status.plan_count++;nav_status.path_cells=0;
 if(start<0||goal_cell<0||isblocked(start)||nav_map[start]>FREE)return false;
 if(!search_frontier && !exit_region && (isblocked(goal_cell)||nav_map[goal_cell]>FREE))return false;
 if(exit_region && sight(p,(XY){gx,gy},true)){
  *wx=gx;*wy=gy;nav_status.goal_x=gx;nav_status.goal_y=gy;
  nav_status.expanded=0;nav_status.path_cells=goal_distance(start);
  return true;
 }
 for(int i=0;i<NAV_CELLS;i++){costs[i]=INF;parents[i]=INF;positions[i]=-1;}
 heap_size=0;costs[start]=0;push(start);int found=-1;unsigned count=0,best_frontier=INF;
 int approach=-1;
 unsigned start_distance=goal_distance(start),best_distance=start_distance;
 float heading_x=cosf(p.h),heading_y=sinf(p.h);
 while(heap_size&&count<NAV_CELLS){
  int i=pop();count++;
  if(search_frontier&&maze_coordinates&&!explore_only){
   unsigned remaining=goal_distance(i);
   if(remaining+3<=start_distance&&remaining<best_distance){
    best_distance=remaining;approach=i;
   }
  }
  if(!search_frontier){
   if(i==goal_cell){found=i;break;}
   if(exit_region && nav_status.state!=NAV_RETURN && i!=start && goal_distance(i)<=3){
    XY q=center(i);
    if(hypotf(q.x-gx,q.y-gy)<EXIT_TOL_M){found=i;break;}
   }
  }
  if(search_frontier&&costs[i]>=2&&frontier(i)){
   if(!maze_coordinates||explore_only){found=i;break;}
   unsigned remaining=goal_distance(i);
   XY q=center(i);
   float dx=q.x-p.x,dy=q.y-p.y,forward=dx*heading_x+dy*heading_y;
   /* Small unknown pockets beside the axle can stay visible through
      several scans. Prefer a reachable opening far enough to observe more. */
   unsigned rank=costs[i]+2*remaining+(forward<0?12:0)+(dx*dx+dy*dy<.25f*.25f?15:0);
   if(rank<best_frontier){best_frontier=rank;found=i;}
  }
  static const int8_t dx[]={-1,1,0,0,-1,1,-1,1},dy[]={0,0,-1,1,-1,-1,1,1};
  for(unsigned k=0;k<(diagonal_route?8u:4u);k++){
   int x=i%NAV_W+dx[k],y=i/NAV_W+dy[k];
   if(x<0||x>=NAV_W||y<0||y>=NAV_W)continue;
   int j=y*NAV_W+x;
   if(isblocked(j)||positions[j]==-2||(!preview && nav_map[j]>FREE))continue;
   if(k>=4 && (!traversable(i+dx[k])||!traversable(i+dy[k]*NAV_W)))continue;
   unsigned cost=costs[i]+(diagonal_route?(k>=4?14:10):1);
   if(preview && nav_map[j]>FREE)cost+=16;
   if(nav_status.state==NAV_RETURN && diagonal_route && (near_wall[j/8]&(1u<<(j%8))))cost+=3;
   if(cost<costs[j]){costs[j]=cost;parents[j]=(uint16_t)i;push(j);}
  }
 }
 /* A wall margin can separate every reachable cell from the unknown cells.
    Advance only along a known clear path, and only for measurable progress. */
 if(found<0)found=approach;
 nav_status.expanded=count;if(found<0)return false;
 XY end=center(found);nav_status.goal_x=end.x;nav_status.goal_y=end.y;nav_status.path_cells=0;
 for(int i=found;i!=start;i=parents[i])nav_status.path_cells++;
 if(preview){
  /* Only the observed, directly visible prefix can become a motor target. */
  float remaining=hypotf(p.x-gx,p.y-gy);
  for(int i=found;i!=start;i=parents[i]){
   XY q=center(i);float d=hypotf(q.x-p.x,q.y-p.y);
   if(d>=.28f && d<=.70f && hypotf(q.x-gx,q.y-gy)+.20f<remaining && sight(p,q,true)){
    *wx=q.x;*wy=q.y;return true;
   }
  }
  return false;
 }
 if(exit_region && sight(p,end,true)){
  *wx=end.x;
  *wy=end.y;
  return true;
 }
 if(found==start){*wx=gx;*wy=gy;return true;}
 int chosen=-1,i=found;
 for(unsigned k=0;k<NAV_CELLS&&i!=start;k++){
  XY q=center(i);
  float dx=q.x-p.x,dy=q.y-p.y;
  /* Look farther down a verified straight before the next corner. */
  if(maze_coordinates && dx*heading_x+dy*heading_y>.35f){
   /* Retain the axle's transverse coordinate on a cardinal A* run.
      Grid-centre quantisation alone must not steer a straight corridor. */
   XY along=q;
   if(i%NAV_W==start%NAV_W && fabsf(heading_x)<.18f)along.x=p.x;
   else if(i/NAV_W==start/NAV_W && fabsf(heading_y)<.18f)along.y=p.y;
   else along=(XY){p.x,p.y};
   if((along.x!=p.x || along.y!=p.y) && sight(p,along,false)){
    *wx=along.x;*wy=along.y;return true;
   }
  }
  float distance=hypotf(dx,dy);
  if((exit_region && distance<=.70f && sight(p,q,true)) ||
     (distance<=.35f && sight(p,q,false))){chosen=i;break;}
  if(parents[i]==INF)return false;
  i=parents[i];
 }
 if(chosen<0)return false;
 XY q=center(chosen);*wx=q.x;*wy=q.y;return true;
}
bool nav_plan(NavPose p,float gx,float gy,bool search_frontier,float *wx,float *wy){
 inflate();
 return plan_on_map(p,gx,gy,search_frontier?PLAN_FRONTIER:PLAN_WAYPOINT,wx,wy);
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
 for(;;){
  int i=y*NAV_W+x;
  bool last=x==ex&&y==ey;
  if(last&&hit)evidence(i,6);
  else if(!(scan_hits[i/8]&(1u<<(i%8))))evidence(i,-2);
  if(last)break;
  int e2=2*e;
  if(e2>=dy){e+=dy;x+=sx;}
  if(e2<=dx){e+=dx;y+=sy;}
 }
}
static XY world(XY q,NavPose p){float c=cosf(p.h),s=sinf(p.h);return (XY){p.x+c*q.x-s*q.y,p.y+s*q.x+c*q.y};}
/* Remove stale occupied cells wholly inside the body mask. A boundary
   cell may also contain a valid hit outside it. */
static void clear_body_mask(NavPose pose){
 XY deck=world((XY){DECK_CENTER_X_M,0},pose);
 int middle=cell(deck.x,deck.y);
 if(middle<0)return;
 int col=middle%NAV_W,row=middle/NAV_W;
 const float rear_radius=.001f*REAR_MASK_RADIUS_MM;
 const float front_radius=.001f*FRONT_MASK_RADIUS_MM;
 int span=(int)ceilf(rear_radius/NAV_RES);
 float c=cosf(pose.h),s=sinf(pose.h),half=.5f*NAV_RES;
 float corner_projection=half*(fabsf(c)+fabsf(s));
 for(int y=row-span;y<=row+span;y++){
  if(y<0||y>=NAV_W)continue;
  for(int x=col-span;x<=col+span;x++){
   if(x<0||x>=NAV_W)continue;
   int index=y*NAV_W+x;
   XY q=center(index);
   float dx=q.x-deck.x,dy=q.y-deck.y;
   /* A cell spanning the divider is safe to clear inside the smaller disk. */
   float radius=dx*c+dy*s+corner_projection<=0 ? rear_radius : front_radius;
   dx=fabsf(dx)+half;dy=fabsf(dy)+half;
   if(dx*dx+dy*dy<=radius*radius && nav_map[index]>0)
    nav_map[index]=0;
  }
 }
}
/* Express one beam in the midpoint axle frame using its angular phase within
   this revolution. Translation is interpolated between the two encoder poses. */
static XY beam_midpoint(const NavScan *scan,unsigned angle,float distance,XY *origin){
 float phase=((angle+360-scan->first_angle)%360)/360.f-.5f;
 float h=phase*scan->sweep.h,c=cosf(scan->pose.h),s=sinf(scan->pose.h);
 origin->x=phase*(c*scan->sweep.x+s*scan->sweep.y)+cosf(h)*LIDAR_X_M-sinf(h)*LIDAR_Y_M;
 origin->y=phase*(-s*scan->sweep.x+c*scan->sweep.y)+sinf(h)*LIDAR_X_M+cosf(h)*LIDAR_Y_M;
 float beam=h+LIDAR_YAW_RAD+LIDAR_ANGLE_SIGN*angle*PI/180;
 return (XY){origin->x+distance*cosf(beam),origin->y+distance*sinf(beam)};
}
void nav_scan(const NavScan *scan,bool refine_pose){
 XY body[NAV_SCAN_POINTS],trans[NAV_SCAN_POINTS];unsigned n=0;
 NavPose p=scan->pose;nav_status.correction_valid=0;
 static XY ray_origins[NAV_SCAN_POINTS]; /* Owned by planner, outside its task stack. */
 uint16_t distant_angles[NAV_SCAN_POINTS];
 unsigned distant_count=0;
 /* Keep the foreground beam, including its measured direction, in each sector. */
 for(unsigned first=0;first<360;first+=4){
  unsigned angle=first,nearest=12001;
  for(unsigned a=first;a<first+4;a++){
   unsigned mm=scan->mm[a];
   if(mm>=80 && mm<nearest && !lidar_self_echo(a,mm)){angle=a;nearest=mm;}
  }
  if(nearest>12000)continue;
  if(nearest>LIDAR_MAX_M*1000){distant_angles[distant_count++]=angle;continue;}
  float d=nearest*.001f;
  body[n]=beam_midpoint(scan,angle,d,&ray_origins[n]);n++;
 }
 if(n<18){if(refine_pose)nav_status.icp_rejected++;obstacle_n=0;return;}
 obstacle_n=n;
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

 /* Adjacent beams can pass a thin wall tip in the same 7 cm cell.
    An actual endpoint takes precedence over free evidence for this scan. */
 memset(scan_hits,0,sizeof scan_hits);
 for(unsigned i=0;i<n;i++){
  obstacles[i]=world(body[i],p);
  int j=cell(obstacles[i].x,obstacles[i].y);
  if(j>=0)scan_hits[j/8]|=1u<<(j%8);
 }
 /* A valid distant return also observes free space up to the mapping limit.
    Zero/masked beams and readings beyond the C1 working range add no ray. */
 for(unsigned i=0;i<distant_count;i++){
  unsigned a=distant_angles[i];
  XY local_origin;
  XY end=world(beam_midpoint(scan,a,LIDAR_MAX_M,&local_origin),p);
  XY origin=world(local_origin,p);ray(origin.x,origin.y,end.x,end.y,false);
 }
 bool new_reference=!maze_coordinates||!previous_n||scan->tick-previous_tick>=1000||
                    hypotf(p.x-previous_pose.x,p.y-previous_pose.y)>=.15f||
                    fabsf(wrap(p.h-previous_pose.h))>=.30f;
 for(unsigned i=0;i<n;i++){XY q=obstacles[i],origin=world(ray_origins[i],p);ray(origin.x,origin.y,q.x,q.y,true);}
 if(new_reference){memcpy(previous,obstacles,n*sizeof(XY));previous_n=n;previous_pose=p;previous_tick=scan->tick;}
 /* Robot has physically occupied this center, but never erase nearby walls. */
 evidence(cell(p.x,p.y),-4);
 clear_body_mask(p);
 nav_status.scan_tick=scan->tick;nav_status.scans++;nav_status.revision++;
 unsigned known=0,occ=0;for(int i=0;i<NAV_CELLS;i++){known+=nav_map[i]!=0;occ+=nav_map[i]>=OCC;}nav_status.known=(uint16_t)known;nav_status.occupied=(uint16_t)occ;
}
bool nav_active(void){return nav_status.state==NAV_EXPLORE||nav_status.state==NAV_TO_EXIT||nav_status.state==NAV_RETURN;}
static void reset_navigation(void){
 memset(&nav_status,0,sizeof nav_status);
 previous_n=obstacle_n=blocked_runs=course_count=0;path_wait_since=0;departure_turn=false;
 had_mapped_route=false;
}
void nav_reset(void){
 memset(nav_map,0,sizeof nav_map);reset_navigation();maze_coordinates=false;
}
void nav_reset_maze(void){nav_reset();maze_coordinates=true;}
bool nav_start(NavPose p,float x,float y,uint32_t tick){
 if(!isfinite(x)||!isfinite(y)||cell(x,y)<0||cell(p.x,p.y)<0||nav_active())return false;
 if(maze_coordinates && nav_status.state!=NAV_IDLE)nav_reset_maze();
 nav_status.home_x=p.x;nav_status.home_y=p.y;nav_status.exit_x=x;nav_status.exit_y=y;nav_status.state=NAV_EXPLORE;
 departure_turn=true;path_wait_since=0;begin_course_leg(p,x,y);nav_status.drive_reason=DRIVE_OK;explore_only=false;mission_start=last_progress=tick;progress_x=p.x;progress_y=p.y;nav_status.exit_ms=nav_status.return_ms=0;blocked_runs=0;return true;
}
bool nav_explore(NavPose p,uint32_t tick){
 if(!nav_start(p,p.x,p.y,tick))return false;
 explore_only=true;return true;
}
bool nav_return(uint32_t tick){
 if(nav_status.state==NAV_IDLE||nav_status.state==NAV_DONE)return false;
 if(nav_status.state==NAV_RETURN)return true;
 if(explore_only&&nav_status.state==NAV_EXPLORE)nav_status.exit_ms=tick-mission_start;
 nav_status.state=NAV_RETURN;return_start=last_progress=tick;
 progress_x=scan_pose.x;progress_y=scan_pose.y;
 course_count=0;had_mapped_route=false;
 blocked_runs=0;return true;}
/* Check once per navigation cycle after braking at the exit. Require a
   panorama acquired after arrival and both wheels below encoder rest speed. */
void nav_exit_handoff(uint32_t tick,float left,float right){
 if(nav_status.state!=NAV_AT_EXIT || fabsf(left)>=.015f || fabsf(right)>=.015f)return;
 uint32_t elapsed=tick-mission_start-nav_status.exit_ms;
 uint32_t age=tick-nav_status.scan_tick;
 if(elapsed>=100 && age<elapsed && age<=250 && obstacle_n>=18)nav_return(tick);
}
void nav_stop(void){nav_status.v=nav_status.w=0;if(nav_active()||nav_status.state==NAV_AT_EXIT)nav_status.state=NAV_STOPPED;}
/* Only for an axle stranded in a rounded inflation cell. Check the entire
   short segment against the occupied squares and the latest lidar surfaces. */
static bool clear_wall_end_step(NavPose p,float heading){
 const float length=1.5f*NAV_RES, clearance=ROBOT_RADIUS_M+NAV_MARGIN_M;
 const float ux=cosf(heading),uy=sinf(heading);
 const float ex=p.x+length*ux,ey=p.y+length*uy;
 const float low_x=fminf(p.x,ex),high_x=fmaxf(p.x,ex);
 const float low_y=fminf(p.y,ey),high_y=fmaxf(p.y,ey);
 const float edge=clearance+.5f*MAZE_WALL_THICKNESS_M;
 if(low_x<edge||low_y<edge||high_x>3.5f-edge||high_y>3.5f-edge||isblocked(cell(ex,ey)))return false;
 int start=cell(p.x,p.y),lo=cell(low_x,low_y),hi=cell(high_x,high_y);
 for(int y=lo/NAV_W;y<=hi/NAV_W;y++)for(int x=lo%NAV_W;x<=hi%NAV_W;x++)
  if(nav_map[y*NAV_W+x]>FREE)return false;
 int r=(int)ceilf(clearance/NAV_RES);
 for(int y=lo/NAV_W-r-1;y<=hi/NAV_W+r+1;y++)for(int x=lo%NAV_W-r-1;x<=hi%NAV_W+r+1;x++){
  if(x<0||y<0||x>=NAV_W||y>=NAV_W||nav_map[y*NAV_W+x]<OCC)continue;
  XY q=center(y*NAV_W+x);
  float dx=fmaxf(0,fmaxf(low_x-q.x,q.x-high_x)-.5f*NAV_RES);
  float dy=fmaxf(0,fmaxf(low_y-q.y,q.y-high_y)-.5f*NAV_RES);
  if(dx*dx+dy*dy<=clearance*clearance){
   /* A 7 cm endpoint square can overlap the margin at the starting axle.
      Only leave an existing overlap: distance from this square increases
      from the first millimetre, and the step ends outside its margin.
      Live lidar must still clear the entire swept footprint below. */
   float nx=p.x-clampf(p.x,q.x-.5f*NAV_RES,q.x+.5f*NAV_RES);
   float ny=p.y-clampf(p.y,q.y-.5f*NAV_RES,q.y+.5f*NAV_RES);
   float end_dx=fmaxf(0,fabsf(ex-q.x)-.5f*NAV_RES);
   float end_dy=fmaxf(0,fabsf(ey-q.y)-.5f*NAV_RES);
   int j=y*NAV_W+x;
   float scan_heading=scan_pose.h+(nav_status.state==NAV_RETURN?PI:0);
   if(!(scan_hits[j/8]&(1u<<(j%8))) ||
      hypotf(p.x-scan_pose.x,p.y-scan_pose.y)>.025f ||
      fabsf(wrap(p.h-scan_heading))>.15f)return false;
   if(nx*nx+ny*ny>clearance*clearance || nx*ux+ny*uy<=0 ||
      end_dx*end_dx+end_dy*end_dy<=clearance*clearance)return false;
  }
  int cx=x-start%NAV_W,cy=y-start/NAV_W;
  if(cx*cx+cy*cy<=r*r){
   float nx=p.x-clampf(p.x,q.x-.5f*NAV_RES,q.x+.5f*NAV_RES);
   float ny=p.y-clampf(p.y,q.y-.5f*NAV_RES,q.y+.5f*NAV_RES);
   if(nx*ux+ny*uy<=0)return false;
  }
 }
 for(unsigned k=0;k<obstacle_n;k++){
  float dx=obstacles[k].x-p.x,dy=obstacles[k].y-p.y;
  float along=clampf(dx*ux+dy*uy,0,length);
  dx-=along*ux;dy-=along*uy;
  if(dx*dx+dy*dy<=clearance*clearance)return false;
 }
 return true;
}
static bool leave_rounded_margin(NavPose p,float limit){
 int start=cell(p.x,p.y);
 if(!maze_coordinates||start<0||!isblocked(start)||nav_map[start]>FREE||limit<=0)return false;
 /* A 6 cm/s command expires and brakes well within the checked segment. */
 if(clear_wall_end_step(p,p.h)){
  nav_status.v=fminf(limit,.06f);
  return true;
 }
 float turn=2*PI;
 for(int i=0;i<8;i++){
  float heading=i*.25f*PI,error=wrap(heading-p.h);
  if(fabsf(error)<fabsf(turn)&&clear_wall_end_step(p,heading))turn=error;
 }
 if(turn==2*PI)return false;
 /* Even a sub-degree error can put the axle on the wrong side of the
    clearance boundary. Move both wheels above breakaway until the actual
    travel heading clears the same segment on the next fresh scan. */
 nav_status.w=copysignf(clampf(2*fabsf(turn),.50f,MAX_OMEGA_RADPS),turn);
 nav_status.drive_reason=WAIT_HEADING;
 return true;
}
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
/* Check a straight swept segment against inflated cells and live returns. */
static bool straight_cruise_clear(NavPose p,float stop){
 if(stop<=0)return false;
 float c=cosf(p.h),s=sinf(p.h);
 int steps=(int)ceilf(stop/(NAV_RES*.5f));
 float step=stop/steps;
 int previous_cell=cell(p.x,p.y);
 for(int i=0;i<=steps;i++){
  int index=cell(p.x+i*step*c,p.y+i*step*s);
  if(isblocked(index)||nav_map[index]>FREE)return false;
  if(index/NAV_W!=previous_cell/NAV_W && index%NAV_W!=previous_cell%NAV_W){
   /* A diagonal sample can straddle a grid corner between two checks. */
   int side_a=index/NAV_W*NAV_W+previous_cell%NAV_W;
   int side_b=previous_cell/NAV_W*NAV_W+index%NAV_W;
   if(isblocked(side_a)||isblocked(side_b)||nav_map[side_a]>FREE||nav_map[side_b]>FREE)return false;
  }
  previous_cell=index;
 }
 float radius=ROBOT_RADIUS_M+NAV_MARGIN_M;
 for(unsigned i=0;i<obstacle_n;i++){
  float dx=obstacles[i].x-p.x,dy=obstacles[i].y-p.y;
  float along=clampf(dx*c+dy*s,0,stop);
  dx-=along*c;dy-=along*s;
  if(dx*dx+dy*dy<=radius*radius)return false;
 }
 return true;
}
/* Check the commanded arc until expiry, then the stopping distance on
   both the same arc and its exit tangent. Heading is the travel heading. */
static bool arc_stop_clear(NavPose p,float speed,float yaw){
 const float reaction=speed*NAV_COMMAND_TIMEOUT_MS*.001f;
 const float brake=speed*speed/(2*NAV_BRAKE_MPS2);
 const float curvature=yaw/speed;
 if(fabsf(yaw)<.001f)return straight_cruise_clear(p,reaction+brake);
 for(int phase=0;phase<2;phase++){
  float distance=phase?brake:reaction;
  if(phase && !straight_cruise_clear(p,brake))return false;
  int n=(int)ceilf(fmaxf(distance/(.5f*NAV_RES),fabsf(curvature*distance)/.12f));
  float step=distance/n,dh=curvature*step;
  for(int k=0;k<n;k++){
   NavPose chord={p.x,p.y,p.h+.5f*dh};
   if(!straight_cruise_clear(chord,step))return false;
   p.x+=step*cosf(chord.h);p.y+=step*sinf(chord.h);p.h+=dh;
  }
 }
 return true;
}
/* Keep a visible waypoint inside the corridor when the travel-side wall
   converges on the current line. Balance both sides in narrow corridors.
   All steering and braking candidates still check the live footprint. */
static XY corridor_guide(NavPose p,XY guide){
 float dx=guide.x-p.x,dy=guide.y-p.y,length=hypotf(dx,dy);
 if(length<.18f || dx*cosf(p.h)+dy*sinf(p.h)<.55f*length)return guide;
 float ux=dx/length,uy=dy/length,left=.31f,right=.31f;
 for(unsigned i=0;i<obstacle_n;i++){
  dx=obstacles[i].x-p.x;dy=obstacles[i].y-p.y;
  float along=dx*ux+dy*uy,side=dy*ux-dx*uy;
  if(along<-.04f || along>fminf(length,.40f) || fabsf(side)<.16f)continue;
  if(side>0)left=fminf(left,side);else right=fminf(right,-side);
 }
 float shift=clampf(left-right,-.10f,.10f);
 if(fabsf(shift)<.015f)return guide;
 float lead=fminf(length,.45f);
 XY target={p.x+lead*ux-shift*uy,p.y+lead*uy+shift*ux};
 return sight(p,target,false)?target:guide;
}
static float turn_speed(float angle){
 /* Interpolate the straight, bend and tight-turn limits continuously. */
 float arc=NAV_ARC_MAX_MPS,tight=NAV_TIGHT_ARC_MAX_MPS;
 if(angle<.78f)return arc+(NAV_MANEUVER_MAX_MPS-arc)*clampf(1-angle/.78f,0,1);
 return tight+(arc-tight)*clampf((1.57f-angle)/.79f,0,1);
}
/* Plan in the direction of travel. For reverse, the virtual heading is the
   tail heading. Angular velocity has the same sign in both frames. */
static void plan_leg(NavPose p,uint32_t tick,float limit,float previous_speed,bool returning){
 float previous_yaw=nav_status.w;
 nav_status.v=nav_status.w=0;
 nav_status.drive_reason=DRIVE_OK;
 if(tick-nav_status.scan_tick>350||obstacle_n<18){nav_status.drive_reason=WAIT_SCAN;return;}
 const float destination_x=returning?nav_status.home_x:nav_status.exit_x;
 const float destination_y=returning?nav_status.home_y:nav_status.exit_y;
 float gx=destination_x,gy=destination_y;
 bool seeking_frontier=explore_only && !returning;
 float distance_left=hypotf(gx-p.x,gy-p.y);
 if(!seeking_frontier && distance_left<(returning?.05f:EXIT_TOL_M)){
  if(returning){nav_status.return_ms=tick-return_start;nav_status.state=NAV_DONE;}
  else{nav_status.exit_ms=tick-mission_start;nav_status.state=NAV_AT_EXIT;}
  return;
 }
 if(tick-(returning?return_start:mission_start)>120000){
  nav_status.drive_reason=LEG_TIMEOUT;nav_status.state=NAV_BLOCKED;return;
 }
 if(returning)limit=fminf(limit,fminf(NAV_RETURN_MAX_MPS,1.8f*distance_left));
 float wx=0,wy=0,corner_distance=INFINITY;
 inflate();
 /* Re-evaluate the shortest observed route first, even between course centres. */
 bool mapped_exit=(returning||maze_coordinates) && !seeking_frontier &&
                  plan_on_map(p,gx,gy,PLAN_DESTINATION,&wx,&wy);
 if(!returning && !mapped_exit && (had_mapped_route || blocked_runs==5))begin_course_leg(p,gx,gy);
 had_mapped_route=mapped_exit;
 if(!mapped_exit && !seeking_frontier && course_count){
  int waypoint=course_cells[0];
  if(course_count>1){
   int next=course_cells[1];
   float distance=hypotf(course_axis(waypoint%5)-p.x,course_axis(waypoint/5)-p.y);
   bool reached=distance<=.11f;
   if(!reached && distance<=.20f && course_id(p.x,p.y)==waypoint){
    reached=sight(p,(XY){course_axis(next%5),course_axis(next/5)},false);
   }
   if(reached)begin_course_leg(p,gx,gy);
  }
  if(course_count){
   waypoint=course_cells[0];
   gx=course_axis(waypoint%5);gy=course_axis(waypoint/5);
  }
 }
 /* When the layout sends us sideways or away near the exit, inspect a
    measured opening first. Keep following a waypoint that makes progress. */
 bool preview=!returning && maze_coordinates && !seeking_frontier && !mapped_exit &&
              distance_left<=1.50f && (!course_count ||
              hypotf(gx-destination_x,gy-destination_y)>distance_left-.15f) &&
              plan_on_map(p,destination_x,destination_y,PLAN_OPENING,&wx,&wy);
 bool ok=mapped_exit || preview || plan_on_map(p,gx,gy,seeking_frontier?PLAN_FRONTIER:PLAN_WAYPOINT,&wx,&wy);
 if(!ok&&!seeking_frontier){
  /* When the nominal next cell is unreachable, explore toward the mission
     exit instead of searching the unknown fringe around that same wall. */
  ok=plan_on_map(p,destination_x,destination_y,PLAN_FRONTIER,&wx,&wy);
  if(!returning)nav_status.state=NAV_EXPLORE;
 }
 else if(ok&&!seeking_frontier){
  if(!returning)nav_status.state=NAV_TO_EXIT;
  /* A visible adjacent course centre is a stable steering target. A* still
     supplies the lookahead when an occupied or unknown cell cuts the line. */
  if(!preview && !mapped_exit && course_count && sight(p,(XY){gx,gy},false)){
   wx=gx;wy=gy;
   /* Consecutive course cells on the same visible axis share a braking horizon. */
   for(unsigned j=1;j<course_count;j++){
    XY next={course_axis(course_cells[j]%5),course_axis(course_cells[j]/5)};
    if(fabsf(next.x-p.x)>.07f && fabsf(next.y-p.y)>.07f){
     float inbound=hypotf(wx-p.x,wy-p.y);
     if(inbound>.03f && (next.x-wx)*(wx-p.x)+(next.y-wy)*(wy-p.y)<.3f*.70f*inbound)
      corner_distance=inbound;
     if(previous_speed>.30f && inbound<.45f && inbound>.03f &&
        (wx-p.x)*cosf(p.h)+(wy-p.y)*sinf(p.h)>.90f*inbound){
      XY lead={wx+.40f*(next.x-wx),wy+.40f*(next.y-wy)};
      if(sight(p,lead,true)){wx=lead.x;wy=lead.y;}
     }
     break;
    }
    if((next.x-wx)*(wx-p.x)+(next.y-wy)*(wy-p.y)<=0 || !sight(p,next,true))break;
    wx=next.x;wy=next.y;
   }
  }
 }
 if(hypotf(p.x-progress_x,p.y-progress_y)>.05f){last_progress=tick;progress_x=p.x;progress_y=p.y;}
 if(ok)path_wait_since=0;
 if(!ok && !path_wait_since){path_wait_since=tick;probe_heading=p.h;}
 if(!ok && tick-last_progress<=15000 && leave_rounded_margin(p,limit)){blocked_runs=0;return;}
 /* A round footprint can observe another angle without translating. Use a
    bounded sweep while the graph is disconnected, then keep the timeout. */
 if(!ok && maze_coordinates && tick-last_progress<=15000 && tick-nav_status.scan_tick<=150 &&
    tick-path_wait_since>=400 && tick-path_wait_since<4000 && cell(p.x,p.y)>=0 &&
    nav_map[cell(p.x,p.y)]<=FREE && hypotf(p.x-scan_pose.x,p.y-scan_pose.y)<.025f){
  float clearance=ROBOT_RADIUS_M+NAV_MARGIN_M;
  bool clear=p.x>=clearance && p.y>=clearance && p.x<=3.5f-clearance && p.y<=3.5f-clearance;
  for(unsigned i=0;clear && i<obstacle_n;i++)
   clear=hypotf(obstacles[i].x-p.x,obstacles[i].y-p.y)>clearance;
  /* A tangent rotation cannot enter a new map cell. Check remembered walls
     against the physical disc too, including corners of occupied squares. */
  int index=cell(p.x,p.y),radius=(int)ceilf(clearance/NAV_RES);
  for(int dy=-radius;clear&&dy<=radius;dy++)for(int dx=-radius;clear&&dx<=radius;dx++){
   int x=index%NAV_W+dx,y=index/NAV_W+dy;
   if(x<0||x>=NAV_W||y<0||y>=NAV_W){clear=false;break;}
   if(nav_map[y*NAV_W+x]<OCC)continue;
   XY q=center(y*NAV_W+x);
   clear=hypotf(fmaxf(0,fabsf(q.x-p.x)-.5f*NAV_RES),
                fmaxf(0,fabsf(q.y-p.y)-.5f*NAV_RES))>ROBOT_RADIUS_M;
  }
  if(clear){
   float sweep=(tick-path_wait_since<1800?.65f:-.65f);
   float error=wrap(probe_heading+sweep-p.h);
   if(fabsf(error)>.07f){
    nav_status.w=copysignf(clampf(2*fabsf(error),.48f,.75f),error);
    nav_status.drive_reason=WAIT_HEADING;return;
   }
  }
 }
 if(!ok){nav_status.drive_reason=WAIT_PATH;++blocked_runs;if(tick-last_progress>15000)nav_status.state=NAV_BLOCKED;return;}blocked_runs=0;

 nav_status.stuck_ms=tick-last_progress;if(nav_status.stuck_ms>15000){nav_status.drive_reason=NO_PROGRESS;nav_status.state=NAV_BLOCKED;return;}
 if(returning && maze_coordinates && distance_left>.45f){
  XY guide=corridor_guide(p,(XY){wx,wy});wx=guide.x;wy=guide.y;
 }
 nav_status.lookahead_x=wx;nav_status.lookahead_y=wy;nav_status.lookahead_valid=1;
 float error=wrap(atan2f(wy-p.y,wx-p.x)-p.h),best=-1e9f;
 limit=clampf(limit,0,NAV_OUTBOUND_MAX_MPS);
 float angle=fabsf(error),distance=hypotf(wx-p.x,wy-p.y);
 /* At departure the axle is at the cell centre. Acquire a transverse
    corridor heading here before translation can sweep toward its side wall. */
 if(!returning && maze_coordinates && hypotf(p.x-nav_status.home_x,p.y-nav_status.home_y)<.12f &&
    departure_turn && angle>.24f && (fabsf(previous_yaw)>.01f || angle>1.15f) && candidate(p,0,0,&best)){
  float yaw=copysignf(clampf(2.2f*angle,.50f,1.45f),error);
  nav_status.w=clampf(yaw,previous_yaw-YAW_STEP,previous_yaw+YAW_STEP);
  nav_status.drive_reason=WAIT_HEADING;return;
 }
 departure_turn=false;
 best=-1e9f;
 float turn_limit=angle<=1.60f?fminf(limit,turn_speed(angle)):0;
 if(turn_limit>0 && tick-nav_status.scan_tick<=150){
  /* Increase the tracking horizon progressively at cruising speed, so a
     small heading error on a distant guide does not provoke a sharp turn. */
  float horizon=.48f+.16f*clampf((previous_speed-.40f)/.40f,0,1);
  float curvature=2*sinf(error)/clampf(distance,.16f,horizon);
  float delay=NAV_COMMAND_TIMEOUT_MS*.001f*NAV_BRAKE_MPS2;
  float stop_limit=sqrtf(delay*delay+2*NAV_BRAKE_MPS2*distance)-delay;
  float allowed=turn_limit;
  if(angle<.40f){
   float straight=clampf(1-angle/.40f,0,1);
   allowed+=(limit-allowed)*straight*straight;
  }
  /* Ease off the previous command on bend entry. Braking distance, local
     curvature and mission speed limits remain hard bounds on this cycle. */
  allowed=fminf(limit,fmaxf(allowed,previous_speed-SPEED_FALL_STEP));
  if(fabsf(curvature)>.001f){
   allowed=fminf(allowed,NAV_OUTBOUND_MAX_OMEGA/fabsf(curvature));
   allowed=fminf(allowed,sqrtf(.52f/fabsf(curvature)));
  }
  /* Approach the observed change of direction at rolling turn speed. */
  if(isfinite(corner_distance)){
   float room=fmaxf(0,corner_distance-.10f);
   allowed=fminf(allowed,sqrtf(NAV_ARC_MAX_MPS*NAV_ARC_MAX_MPS+2*NAV_BRAKE_MPS2*room));
  }
  float rise=SPEED_RISE_STEP;
  if(previous_speed>.18f && angle<.20f && distance>.45f)rise=.14f;
  float speed=fminf(allowed,fminf(stop_limit,previous_speed+rise));
  int attempts=(previous_speed>.30f && angle>.18f)?3:1;
  for(int attempt=0;attempt<attempts && speed>.02f;attempt++,speed*=.64f){
   float yaw=clampf(speed*curvature,previous_yaw-YAW_STEP,previous_yaw+YAW_STEP);
   if(speed*fabsf(yaw)<=.52f && fabsf(yaw-speed*curvature)<.30f &&
      arc_stop_clear(p,speed,yaw)){
    nav_status.v=speed;nav_status.w=yaw;return;
   }
  }
 }
 /* Tight passages use the existing checked local velocity samples. */
 turn_limit=fminf(turn_limit,previous_speed+SPEED_RISE_STEP);
 const float speeds[]={0.0f,turn_limit,fminf(turn_limit,MAX_SPEED_MPS),
                       fminf(turn_limit,.24f),fminf(turn_limit,.20f),fminf(turn_limit,.14f),fminf(turn_limit,.07f)};
 float moving_quality=-1e9f,moving_v=0,moving_w=0;
 for(unsigned vi=0;vi<sizeof speeds/sizeof speeds[0];vi++){
  if(vi && speeds[vi]==speeds[vi-1])continue;
  for(int wi=-4;wi<=5;wi++){
  float v=speeds[vi],w=wi*NAV_OUTBOUND_MAX_OMEGA/4,clear=0;
  /* Resolve small tracking errors without alternating fixed-rate left/right turns. */
  if(wi==5){
   if(v<=0 || angle>=.16f || angle<.005f)continue;
   w=2.0f*error;
  }
  /* Reserve the slowest angular step for moving arcs. A pivot at twice
     that rate clears the 25 mm/s wheel breakaway threshold with margin. */
  if(v==0 && abs(wi)==1)continue;
  /* For a moderate heading change, allow a slow arc only when it
     reduces heading error and passes the same swept-footprint checks. */
  w=clampf(w,previous_yaw-YAW_STEP,previous_yaw+YAW_STEP);
  if(angle>.55f && v>0){
   if(w*error<=0)continue;
   float radius=.12f+.12f*clampf((1.6f-angle)/1.05f,0,1);
   v=fminf(v,fabsf(w)*radius);
  }
  if(!candidate(p,v,w,&clear))continue;
  float remaining=fabsf(wrap(error-w*0.45f));float quality=2*v-1.2f*remaining+.05f*fminf(clear,1.0f)-.02f*fabsf(w);
  /* A stationary, aligned candidate scores well even when a clear arc
     can carry the axle past a wall end. Retain the best such arc. */
  if(v>0 && angle<=.55f && quality>moving_quality){
   float heading=p.h+.3f*w;
   float dx=wx-p.x,dy=wy-p.y;
   if(dx*cosf(heading)+dy*sinf(heading)>.3f*v){
    moving_quality=quality;moving_v=v;moving_w=w;
   }
  }
  if(quality>best){best=quality;nav_status.v=v;nav_status.w=w;}
  }
 }
 if(nav_status.v==0 && moving_v>0){
  nav_status.v=moving_v;nav_status.w=moving_w;
 }
 /* Parallel walls constrain lateral clearance. Braking needs space ahead
    along the straight swept path, even with a small heading error. */
 if(angle<.18f && fabsf(previous_yaw)<=YAW_STEP && tick-nav_status.scan_tick<=150 && nav_status.v<turn_limit){
  float distance=hypotf(wx-p.x,wy-p.y);
  for(unsigned k=1;k<sizeof speeds/sizeof speeds[0];k++){
   float speed=speeds[k];
   if(speed<=nav_status.v)break;
   float stop=speed*NAV_COMMAND_TIMEOUT_MS*.001f+speed*speed/(2*NAV_BRAKE_MPS2);
   if(stop<=distance && straight_cruise_clear(p,stop)){
    nav_status.v=speed;nav_status.w=0;break;
   }
  }
 }
 if(nav_status.v==0.0f){
  nav_status.drive_reason=nav_status.w!=0.0f?WAIT_HEADING:WAIT_CLEARANCE;
 }
}
void nav_step(NavPose p,uint32_t tick,float limit){
 nav_status.lookahead_valid=0;
 if(!nav_active()){nav_status.v=nav_status.w=0;return;}
 bool returning=nav_status.state==NAV_RETURN;
 if(returning)p.h=wrap(p.h+PI);
 plan_leg(p,tick,limit,returning?-nav_status.v:nav_status.v,returning);
 if(returning)nav_status.v=-nav_status.v;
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
