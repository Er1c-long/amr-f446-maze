#ifndef COURSE_ROUTE_H
#define COURSE_ROUTE_H
#include "app_config.h"
#include <math.h>
#include <stdbool.h>
#include <stdint.h>

/* Number a course cell x+5*y from the bottom left. Each edge is an interior wall. */
static inline bool course_edge(int a,int b){
 static const uint8_t walls[][2]={
  {20,21},{5,6},{10,11},{1,6},{11,12},{16,17},{17,22},{18,23},
  {17,18},{7,12},{8,13},{13,14},{3,8},{3,4}
 };
 if(a<0||a>=25||b<0||b>=25)return false;
 if(a>b){int t=a;a=b;b=t;}
 if(b-a!=5 && !(b-a==1 && a/5==b/5))return false;
 for(unsigned i=0;i<sizeof walls/sizeof *walls;i++)
  if(a==walls[i][0] && b==walls[i][1])return false;
 return true;
}
static inline int course_id(float x,float y){
 if(!(x>=0&&x<3.5f&&y>=0&&y<3.5f))return -1;
 return (int)(x/.7f)+5*(int)(y/.7f);
}
static inline float course_axis(int i){return (i+.5f)*.7f;}
/* Each state is a cell and its arrival heading (east, north, west, south).
   The lower bound counts straight travel only. Turns add nominal travel time. */
static inline int course_distance(int a, int b){
 int dx=a%5-b%5, dy=a/5-b/5;
 return (dx<0?-dx:dx)+(dy<0?-dy:dy);
}

static inline unsigned course_path_weighted(int start, int end, float heading, uint8_t path[25],
                                   bool (*edge_open)(int,int),float (*extra_cost)(int,int)){
 if(start<0 || start>=25 || end<0 || end>=25 || start==end || !isfinite(heading))return 0;
 const int steps[4]={1,5,-1,-5};
 const float quarter=1.57079633f;
 const float travel=.70f/NAV_OUTBOUND_MAX_MPS;
 float elapsed[100];
 int8_t parent[100];
 bool visited[100]={false};
 for(int state=0;state<100;state++)elapsed[state]=INFINITY;
 for(int dir=0;dir<4;dir++){
  int next=start+steps[dir];
  if(!edge_open(start,next))continue;
  int state=4*next+dir;
  float angle=fabsf(remainderf(dir*quarter-heading,4*quarter));
  elapsed[state]=travel+angle/NAV_OUTBOUND_MAX_OMEGA+(extra_cost?extra_cost(start,next):0);
  parent[state]=-1;
 }
 for(;;){
  int best=-1;
  float bound=INFINITY;
  for(int state=0;state<100;state++){
   if(visited[state] || !isfinite(elapsed[state]))continue;
   float estimate=elapsed[state]+course_distance(state/4,end)*travel;
   if(estimate<bound){bound=estimate;best=state;}
  }
  if(best<0)return 0;
  int here=best/4;
  if(here==end){
   unsigned count=0;
   for(int state=best;state>=0;state=parent[state]){
    if(count>=25)return 0;
    path[count++]=(uint8_t)(state/4);
   }
   for(unsigned i=0;i<count/2;i++){
    uint8_t swap=path[i];path[i]=path[count-1-i];path[count-1-i]=swap;
   }
   return count;
  }
  visited[best]=true;
  for(int dir=0;dir<4;dir++){
   int next=here+steps[dir];
   if(!edge_open(here,next))continue;
   int state=4*next+dir;
   int turns=(dir-best%4+4)%4;
   if(turns==3)turns=1;
   float cost=elapsed[best]+travel+turns*quarter/NAV_OUTBOUND_MAX_OMEGA+(extra_cost?extra_cost(here,next):0);
   if(cost<elapsed[state]){
    elapsed[state]=cost;
    parent[state]=(int8_t)best;
   }
  }
 }
}
static inline unsigned course_path_with_edges(int start,int end,float heading,uint8_t path[25],bool (*edge_open)(int,int)){
 return course_path_weighted(start,end,heading,path,edge_open,0);
}
static inline unsigned course_path(int start,int end,float heading,uint8_t path[25]){
 return course_path_with_edges(start,end,heading,path,course_edge);
}
#endif
