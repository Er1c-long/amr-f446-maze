#ifndef COURSE_ROUTE_H
#define COURSE_ROUTE_H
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
/* Breadth-first search on the 25-cell course. Fine-grid A* and live scan
   clearance still validate the movement toward each successive centre. */
static inline unsigned course_path(int start,int end,uint8_t path[25]){
 if(start<0||start>=25||end<0||end>=25)return 0;
 int8_t parent[25];uint8_t queue[25];unsigned head=0,tail=1;
 for(int i=0;i<25;i++)parent[i]=-1;
 parent[start]=start;queue[0]=start;
 const int step[]={5,1,-1,-5};
 while(head<tail&&parent[end]<0){
  int here=queue[head++];
  for(unsigned k=0;k<4;k++){
   int to=here+step[k];
   if(course_edge(here,to)&&parent[to]<0){parent[to]=here;queue[tail++]=to;}
  }
 }
 if(parent[end]<0)return 0;
 unsigned n=0;
 for(int i=end;i!=start;i=parent[i])path[n++]=i;
 for(unsigned i=0;i<n/2;i++){uint8_t t=path[i];path[i]=path[n-1-i];path[n-1-i]=t;}
 return n;
}
#endif
