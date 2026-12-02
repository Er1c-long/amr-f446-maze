#include "board.h"
#include "app.h"
#include "app_config.h"
#include "cmsis_os2.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>

#define PI 3.14159265358979323846f
#define RX_SIZE 256u
/* Only control owns pose. All multi-field snapshots use a short IRQ lock. */
typedef struct { float x,y,h,vl,vr; uint32_t state,fault; } Pose;
typedef struct { float i,prev; } PID;
AppDiagnostics app_diag;
volatile int32_t dbg_cmd_l,dbg_cmd_r,dbg_vl,dbg_vr,dbg_pid_l,dbg_pid_r,dbg_applied_l,dbg_applied_r;
osMessageQueueId_t Q_Lidar,Q_Cmd,Q_Path;
osSemaphoreId_t imu_sem;
osMutexId_t i2c_mutex,nav_mutex;
osThreadId_t rx_thread;
osThreadId_t threads[7];
static uint32_t task_last[7];
static void observed(unsigned i){uint32_t now=osKernelGetTickCount();uint32_t gap=now-task_last[i];if(task_last[i]&&gap>app_diag.task_gap_ms_max[i])app_diag.task_gap_ms_max[i]=gap;task_last[i]=now;app_diag.task_runs[i]++;}
static Pose pose={0,0,PI/2,0,0,0,0};
static volatile uint32_t stop_epoch,stop_latch=1,reset_request,imu_ready,imu_stamp,lidar_stamp;
static volatile uint32_t gyro_cal_epoch;
static volatile float gyro_rate;
static volatile uint32_t faults;
uint8_t dma_rx[2*LIDAR_HALF];
static uint8_t blocks[LIDAR_POOL][LIDAR_HALF];
static volatile uint8_t block_used[LIDAR_POOL];
static uint32_t block_seq,path_epoch;
uint8_t rx_byte;
static uint8_t rx_ring[RX_SIZE];
static volatile uint32_t rx_head,rx_tail,tx_busy;
static volatile bool report_encoders;
static uint16_t ranges[360];

/* Called for valid C1 samples only. Reserve zero for missing data.
   A return inside the bias is conservatively reported as very close. */
static uint16_t calibrated_range_mm(uint16_t distance_q2)
{
    unsigned raw_mm = distance_q2 / 4u;
    return raw_mm > LIDAR_RANGE_BIAS_MM ? raw_mm - LIDAR_RANGE_BIAS_MM : 1u;
}
/* Keep sparse returns through one telemetry sweep (10 sectors at 50 ms). */
static uint32_t range_seen_ms[360];
#define RANGE_MAX_AGE_MS 500u
static uint8_t tx_buffer[768];
static float target_x,target_y;
static uint32_t us(void){return DWT->CYCCNT;}
static uint32_t lock(void){uint32_t p=__get_PRIMASK();__disable_irq();return p;}
static void unlock(uint32_t p){__set_PRIMASK(p);}
static float clip(float x,float a,float b){return x<a?a:x>b?b:x;}
static float wrap(float a){while(a>PI)a-=2*PI;while(a<-PI)a+=2*PI;return a;}
static Pose snapshot(void){uint32_t p=lock();Pose s=pose;unlock(p);return s;}
void fail(uint32_t f){uint32_t p=lock();faults|=f;stop_latch=1;board_stop();unlock(p);}
static void period(uint32_t *deadline,uint32_t dt,unsigned index){
 *deadline+=dt;uint32_t now=osKernelGetTickCount();
 if((int32_t)(*deadline-now)>0)osDelayUntil(*deadline);
 else {app_diag.task_late[index]++;if(index==0)app_diag.control_late++;*deadline=now;osDelay(1);}
}
static float pid(PID *p,float e,float dt,float kp,float ki,float kd,float lim){
 float next=clip(p->i+e*dt,-lim,lim);
 float u=kp*e+ki*next+kd*(e-p->prev)/dt;
 if(fabsf(u)<lim || u*e<0)p->i=next;
 p->prev=e;return clip(u,-lim,lim);
}
static bool i2c_take(void){
 uint32_t t=us();bool ok=osMutexAcquire(i2c_mutex,5)==osOK;
 uint32_t d=(us()-t)/(SystemCoreClock/1000000u);if(d>app_diag.i2c_wait_us_max)app_diag.i2c_wait_us_max=d;return ok;
}
bool regwrite(uint8_t reg,uint8_t value){return HAL_I2C_Mem_Write(&hi2c2,MPU_ADDR,reg,1,&value,1,4)==HAL_OK;}
static int16_t be16(const uint8_t *b){return (int16_t)((uint16_t)b[0]<<8|b[1]);}
/* A level chassis may carry a tilted IMU. Learn the chassis yaw axis at rest. */
typedef struct {
 unsigned samples;
 int32_t left, right;
 float low, high, gravity_sum[3], gyro_sum[3];
} GyroCalibration;
static float yaw_axis[3]={0,0,1};

static bool gyro_cal_sample(GyroCalibration *cal, const float gyro[3], const uint8_t *raw, float *bias){
 int32_t left,right;
 float z=gyro[2];
 board_encoder_snapshot(&left,&right);
 if(left!=cal->left || right!=cal->right ||
    fmaxf(fabsf(z),fmaxf(fabsf(gyro[0]),fabsf(gyro[1])))>15.0f*PI/180.0f){
  cal->left=left;
  cal->right=right;
  cal->samples=0;
  return false;
 }
 if(cal->samples==0){
  cal->low=cal->high=z;
  for(unsigned i=0;i<3;i++){cal->gravity_sum[i]=0;cal->gyro_sum[i]=0;}
 }
 cal->low=fminf(cal->low,z);
 cal->high=fmaxf(cal->high,z);
 if(cal->high-cal->low>2.0f*PI/180.0f){
  cal->samples=0;
  return false;
 }
 for(unsigned i=0;i<3;i++){
  cal->gravity_sum[i]+=be16(raw+2*i);
  cal->gyro_sum[i]+=gyro[i];
 }
 if(++cal->samples<200)return false;
 float norm=sqrtf(cal->gravity_sum[0]*cal->gravity_sum[0]+cal->gravity_sum[1]*cal->gravity_sum[1]+cal->gravity_sum[2]*cal->gravity_sum[2]);
 if(norm<13000.0f*cal->samples || norm>19500.0f*cal->samples){cal->samples=0;return false;}
 /* Preserve the polarity established with the original Z axis. */
 float scale=copysignf(1.0f/norm,cal->gravity_sum[2]);
 *bias=0;
 for(unsigned i=0;i<3;i++){
  yaw_axis[i]=cal->gravity_sum[i]*scale;
  *bias+=yaw_axis[i]*cal->gyro_sum[i]/cal->samples;
 }
 return true;
}

void imu_task(void *arg){
 (void)arg;unsigned bad_reads=0;
 GyroCalibration cal={0};
 uint32_t seen_epoch=gyro_cal_epoch;
 bool recovering=false;
 float bias=0;
 for(;;){
  osSemaphoreAcquire(imu_sem,osWaitForever);observed(1);uint32_t t=us();uint8_t b[14];
  uint32_t epoch=gyro_cal_epoch;
  if(epoch!=seen_epoch){
   cal.samples=0;
   recovering=false;
   if((faults&F_IMU) && stop_latch){
    if(!i2c_take())continue;
    imu_configured=board_recover_imu();
    osMutexRelease(i2c_mutex);
    recovering=imu_configured;
   }
   seen_epoch=epoch;
  }
  if(!imu_configured)continue;
  bool read=false;
  for(unsigned attempt=0;attempt<3&&!read;attempt++){
   if(i2c_take()){app_diag.imu_locks++;read=HAL_I2C_Mem_Read(&hi2c2,MPU_ADDR,0x3B,1,b,14,4)==HAL_OK;osMutexRelease(i2c_mutex);}
   if(!read)osDelay(1);
  }
  if(!read){cal.samples=0;app_diag.imu_errors++;if(++bad_reads>=3)fail(F_IMU);continue;}
  bad_reads=0;
  float gyro[3];
  for(unsigned i=0;i<3;i++)gyro[i]=be16(b+8+2*i)*(PI/(180.0f*131.0f))*GYRO_Z_SIGN;
  bool ready=imu_ready || gyro_cal_sample(&cal,gyro,b,&bias);
  float yaw=gyro[0]*yaw_axis[0]+gyro[1]*yaw_axis[1]+gyro[2]*yaw_axis[2];
  uint32_t stamp=osKernelGetTickCount();
  uint32_t key=lock();
  if(epoch!=gyro_cal_epoch){unlock(key);continue;}
  gyro_rate=ready ? yaw-bias : 0.0f;
  imu_stamp=stamp;
  imu_ready=ready;
  if(ready && recovering && stop_latch){
   faults &= ~F_IMU;
   recovering=false;
  }
  unlock(key);
  app_diag.imu_samples++;
  uint32_t d=(us()-t)/(SystemCoreClock/1000000u);if(d>app_diag.imu_us_max)app_diag.imu_us_max=d;
 }
}
void app_timer_isr(void){if(imu_sem&&osSemaphoreRelease(imu_sem)!=osOK)app_diag.imu_missed++;}
/* DMA-owned bytes are copied to a pool slot before publication. Consumer owns slot until release. */
static void lidar_half(uint32_t half){
 if(!Q_Lidar)return;
 uint32_t sequence=block_seq++;
 uint32_t slot;for(slot=0;slot<LIDAR_POOL;slot++)if(!block_used[slot])break;
 if(slot==LIDAR_POOL){app_diag.lidar_drop++;return;}
 block_used[slot]=1;memcpy(blocks[slot],dma_rx+half*LIDAR_HALF,LIDAR_HALF);
 Block d={slot,half,sequence};
 if(osMessageQueuePut(Q_Lidar,&d,0,0)!=osOK){block_used[slot]=0;app_diag.lidar_drop++;}
}
void reset_lidar_pool(void){
    memset((void*)block_used,0,sizeof block_used);
    block_seq=0;
}
void lidar_task(void *arg){
 (void)arg;
 uint8_t frame[5];unsigned used=0;uint32_t expect=0;
 const uint8_t descriptor[7]={0xA5,0x5A,0x05,0x00,0x00,0x40,0x81};
 unsigned descriptor_used=0;bool scan_ready=false;
 uint32_t last_progress=osKernelGetTickCount();
 for(;;){Block d;
  /* Allow spin-up before the first DMA block and scan descriptor. */
  if(osKernelGetTickCount()-last_progress>=(scan_ready?1500u:15000u)){
   if(!stop_latch)fail(F_LIDAR);
   if(!lidar_restart())fail(F_LIDAR);
   scan_ready=false;descriptor_used=0;used=0;expect=0;
   memset(ranges,0,sizeof ranges);
   last_progress=osKernelGetTickCount();
  }
  if(osMessageQueueGet(Q_Lidar,&d,0,150)!=osOK)continue;
  observed(2);uint32_t t=us();
  if(d.sequence!=expect)used=0;
  expect=d.sequence+1;
  for(unsigned k=0;k<LIDAR_HALF;k++){
   uint8_t byte=blocks[d.slot][k];
   if(!scan_ready){
    if(byte==descriptor[descriptor_used]){descriptor_used++;if(descriptor_used==7)scan_ready=true;}
    else descriptor_used=byte==0xA5?1:0;
    continue;
   }
   frame[used++]=byte;if(used<5)continue;
   if(((frame[0]^(frame[0]>>1))&1) && (frame[1]&1)){
    uint16_t aq=(frame[1]>>1)|((uint16_t)frame[2]<<7),dq=frame[3]|((uint16_t)frame[4]<<8);
    if(aq<23040 && dq>=200 && (frame[0]>>2)>0){
     unsigned a=(aq+32)/64;if(a==360)a=0;
     lidar_stamp=osKernelGetTickCount();
     ranges[a] = calibrated_range_mm(dq);
     range_seen_ms[a]=lidar_stamp;
     app_diag.lidar_points++;last_progress=lidar_stamp;
    }used=0;
   }else{memmove(frame,frame+1,4);used=4;}
  }
  __DMB();block_used[d.slot]=0;app_diag.lidar_blocks++;
  uint32_t dt=(us()-t)/(SystemCoreClock/1000000u);if(dt>app_diag.lidar_us_max)app_diag.lidar_us_max=dt;
 }
}
void HAL_UART_RxHalfCpltCallback(UART_HandleTypeDef *h){if(h==&huart1)lidar_half(0);}
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *h){
 if(h==&huart1)lidar_half(1);
 if(h==&huart3){uint32_t next=(rx_head+1)%RX_SIZE;
  if(next!=rx_tail){rx_ring[rx_head]=rx_byte;__DMB();rx_head=next;}else{app_diag.rx_overflow++;fail(F_UART);}
  if(rx_thread)osThreadFlagsSet(rx_thread,1);
  if(HAL_UART_Receive_IT(&huart3,&rx_byte,1)!=HAL_OK)fail(F_UART);
 }
}
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *h){if(h==&huart3)tx_busy=0;}
void HAL_UART_ErrorCallback(UART_HandleTypeDef *h){(void)h;app_diag.uart_errors++;fail(F_UART);}
static void parse(char *line){
 Cmd c={0};char *end;c.epoch=stop_epoch;
 if(!strcmp(line,"ENC ON")){report_encoders=true;return;}
 if(!strcmp(line,"ENC OFF")){report_encoders=false;return;}
 if(!strcmp(line,"STOP")){stop_latch=1;stop_epoch++;board_stop();c.kind=2;}
 else if(!strcmp(line,"RESET")){c.kind=3;}
 else if(!strncmp(line,"GOTO ",5)){
  char *p=line+5;c.x=strtof(p,&end);if(end==p)goto bad;p=end;
  c.y=strtof(p,&end);if(end==p)goto bad;while(*end==' ')end++;
  if(*end || !isfinite(c.x)||!isfinite(c.y)||fabsf(c.x)>2||fabsf(c.y)>2)goto bad;
  c.kind=1;
 }else goto bad;
 if(osMessageQueuePut(Q_Cmd,&c,0,0)!=osOK){app_diag.cmd_drop++;if(c.kind!=2)fail(F_UART);}return;
 bad:app_diag.invalid_commands++;
}
void rx_task(void *arg){
 (void)arg;char line[80];unsigned n=0;bool discard=false;
 for(;;){osThreadFlagsWait(1,osFlagsWaitAny,osWaitForever);observed(3);
  while(rx_tail!=rx_head){char c=rx_ring[rx_tail];rx_tail=(rx_tail+1)%RX_SIZE;
   if(c=='\r')continue;
   if(c=='\n'){if(!discard){line[n]=0;parse(line);}n=0;discard=false;}
   else if(n<sizeof(line)-1&&!discard)line[n++]=c;
   else{discard=true;app_diag.invalid_commands++;}
  }
 }
}
/* Piecewise axis-aligned route: origin -> (0, target.y for |y|<=.7 else .7) -> target.
   Negative-y target mirrors the junction. This is NOT autonomous maze planning. */
static bool segment(Point *p,unsigned *n,float x0,float y0,float x1,float y1){
 float dist=hypotf(x1-x0,y1-y0);unsigned steps=(unsigned)ceilf(dist/WAYPOINT_STEP_M);
 for(unsigned i=1;i<=steps;i++){
  if(*n==PATH_CAP)return false;
  float a=(float)i/steps;
  p[*n]=(Point){x0+a*(x1-x0),y0+a*(y1-y0),0,x1,y1,atan2f(y1-y0,x1-x0)};
  (*n)++;
 }
 return true;
}
static bool reached_waypoint(Point p, Pose s){
 if(hypotf(p.x-s.x,p.y-s.y)<POSITION_TOL_M)return true;
 float dx=p.end_x-p.x,dy=p.end_y-p.y;
 return hypotf(dx,dy)>.001f && (s.x-p.x)*dx+(s.y-p.y)*dy>=0;
}

/* Follow the infinite segment centreline with a bounded lookahead. At a
   corner, align the axle in place before enabling forward translation. */
static void route_wheels(Point goal, Pose s, bool reverse, float limit, float yaw_rate,
                         bool *turning, float *left, float *right){
 float ux=cosf(goal.axis),uy=sinf(goal.axis);
 float dx=goal.end_x-s.x,dy=goal.end_y-s.y;
 float along=dx*ux+dy*uy, cross=-dx*uy+dy*ux;
 float aim=goal.axis+atan2f(cross,TRACK_LOOKAHEAD_M);
 if(along<=0 || (along<POSITION_TOL_M && fabsf(cross)>=POSITION_TOL_M)){
  aim=atan2f(dy,dx);
 }
 float error=wrap(aim+(reverse?PI:0)-s.h);
 if(fabsf(error)>.65f)*turning=true;
 if(*turning && fabsf(error)<.085f && fabsf(yaw_rate)<.45f)*turning=false;
 float max_w=2*limit/WHEEL_BASE_M;
 float w=clip(4.5f*error-.28f*yaw_rate,-max_w,max_w);
 float v=0;
 if(!*turning){
  v=fminf(limit,2.4f*hypotf(dx,dy))*cosf(error);
  if(reverse)v=-v;
 }
 *left=v-w*WHEEL_BASE_M*.5f;
 *right=v+w*WHEEL_BASE_M*.5f;
 float peak=fmaxf(fabsf(*left),fabsf(*right));
 if(peak>limit){*left*=limit/peak;*right*=limit/peak;}
}
/* Debugger-callable deterministic tests of actual path and PID implementation.
 * Returns 0 on pass; bits: 1 endpoint,2 non-axis segment,4 capacity,8 PID limits. */
uint32_t app_logic_selftest(void){
 Point points[PATH_CAP];uint32_t result=0;
 const float targets[3][2]={{0,1.4f},{-.7f,.7f},{.7f,-.7f}};
 for(unsigned trial=0;trial<3;trial++){
  unsigned n=0;float x=targets[trial][0],y=targets[trial][1],j=clip(y,-.7f,.7f);
  bool ok=segment(points,&n,0,0,0,j)&&segment(points,&n,0,j,x,j)&&segment(points,&n,x,j,x,y);
  if(!ok||!n||hypotf(points[n-1].x-x,points[n-1].y-y)>.0001f)result|=1;
  float px=0,py=0;
  for(unsigned k=0;k<n;k++){float dx=fabsf(points[k].x-px),dy=fabsf(points[k].y-py);
   if((dx>.0001f&&dy>.0001f)||hypotf(dx,dy)>WAYPOINT_STEP_M+.0001f)result|=2;
   px=points[k].x;py=points[k].y;
  }
 }
 unsigned n=PATH_CAP;if(segment(points,&n,0,0,1,1)||n!=PATH_CAP)result|=4;
 PID p={0};for(unsigned k=0;k<1000;k++){float v=pid(&p,100,.01f,2,3,0,.65f);if(!isfinite(v)||fabsf(v)>.65001f||fabsf(p.i)>.0001f)result|=8;}
 return result;
}
void planner_task(void *arg){
 (void)arg;Point points[PATH_CAP];
 for(;;){Cmd c;osMessageQueueGet(Q_Cmd,&c,0,osWaitForever);observed(4);app_diag.cmd_taken++;
  osMutexAcquire(nav_mutex,osWaitForever);
  if(c.kind==2){stop_latch=1;osMessageQueueReset(Q_Path);}
  else if(c.kind==3){
   if(snapshot().state!=1){
    stop_latch=1;
    uint32_t key=lock();
    imu_ready=0;
    gyro_cal_epoch++;
    reset_request=1;
    unlock(key);
    osMessageQueueReset(Q_Path);
   }
  }else if(c.kind==1){Pose s=snapshot();
   if(c.epoch!=stop_epoch||s.state==1||faults||!imu_ready||hypotf(s.x,s.y)>POSITION_TOL_M){app_diag.invalid_commands++;}
   else{unsigned n=0;float j=c.x==0.0f?c.y:clip(c.y,-0.70f,0.70f);
    bool ok=segment(points,&n,s.x,s.y,0,j)&&segment(points,&n,0,j,c.x,j)&&segment(points,&n,c.x,j,c.x,c.y);
    if(ok&&n){points[n-1].last=1;osMessageQueueReset(Q_Path);
     for(unsigned k=0;k<n;k++){
      if(osMessageQueuePut(Q_Path,&points[k],0,0)!=osOK){ok=false;break;}
      app_diag.path_sent++;
     }
     if(ok){path_epoch++;target_x=c.x;target_y=c.y;uint32_t key=lock();if(c.epoch==stop_epoch&&!faults)stop_latch=0;unlock(key);}else{app_diag.path_overflow++;stop_latch=1;}
    }else app_diag.invalid_commands++;
   }
  }osMutexRelease(nav_mutex);
 }
}
void control_task(void *arg){
 (void)arg;uint32_t deadline=osKernelGetTickCount(),previous=deadline;
 int32_t oldl=0,oldr=0;board_encoder_snapshot(&oldl,&oldr);uint32_t speed_start=deadline;
 float speed_sum_l=0,speed_sum_r=0,vl_filtered=0,vr_filtered=0,applied_l=0,applied_r=0;
 Point goal={0};uint32_t seen_path_epoch=0;bool have=false;PID l={0},r={0};float stall_l=0,stall_r=0;uint32_t nav_start=0;
 bool turning=false;
 for(;;){observed(0);uint32_t begin=us(),now=osKernelGetTickCount();float dt=(now-previous)*0.001f;if(dt<=0)dt=.01f;previous=now;
  int32_t nl,nr;board_encoder_snapshot(&nl,&nr);
  float dl=LEFT_ENCODER_SIGN*(int32_t)((uint32_t)nl-(uint32_t)oldl)*2*PI*WHEEL_RADIUS_M/ENCODER_COUNTS_PER_REV;
  float dr=RIGHT_ENCODER_SIGN*(int32_t)((uint32_t)nr-(uint32_t)oldr)*2*PI*WHEEL_RADIUS_M/ENCODER_COUNTS_PER_REV;oldl=nl;oldr=nr;
  /* With B stuck, A edges alone cannot give left wheel direction. While
     driving, cap suspect travel using the differential-drive relationship. */
  if(dl!=0.0f && board_left_phase_stuck() && imu_ready && now-imu_stamp<40){
   /* At a slow push the two wheels can pulse in adjacent control cycles. */
   float right_reference=dr;
   if(right_reference==0.0f)right_reference=vr_filtered*dt;
   float expected_left=right_reference-WHEEL_BASE_M*gyro_rate*dt;
   const float half_count=PI*WHEEL_RADIUS_M/ENCODER_COUNTS_PER_REV;
   if(!stop_latch){
    float plausible=fabsf(expected_left)+half_count;
    dl=copysignf(fminf(fabsf(dl),plausible),expected_left);
   }else if(fabsf(expected_left)>half_count){
    dl=copysignf(fabsf(dl),expected_left);
   }
  }
  speed_sum_l+=dl;speed_sum_r+=dr;uint32_t speed_ms=now-speed_start;
  if(speed_ms>=WHEEL_SPEED_WINDOW_MS){
   float seconds=speed_ms*.001f;
   float weight=seconds/(seconds+.050f);
   vl_filtered+=weight*(speed_sum_l/seconds-vl_filtered);
   vr_filtered+=weight*(speed_sum_r/seconds-vr_filtered);
   speed_sum_l=speed_sum_r=0;
   speed_start=now;
  }
  Pose s=snapshot();float dh=(dr-dl)/WHEEL_BASE_M;
  if(imu_ready&&now-imu_stamp<40){
   /* A lifted chassis can rotate while the encoders are motionless. */
   if(stop_latch && dl==0 && dr==0)dh=gyro_rate*dt;
   else dh=.95f*gyro_rate*dt+.05f*dh;
  }
  s.x+=(dl+dr)*.5f*cosf(s.h+dh*.5f);s.y+=(dl+dr)*.5f*sinf(s.h+dh*.5f);s.h=wrap(s.h+dh);s.vl=vl_filtered;s.vr=vr_filtered;
  if(board_estop())fail(F_ESTOP);
  if(!stop_latch){if(now-imu_stamp>50)fail(F_IMU);if(now-lidar_stamp>500)fail(F_LIDAR);if(dt>.03f)fail(F_TIMING);}
  if(osMutexAcquire(nav_mutex,0)==osOK){
   if(seen_path_epoch!=path_epoch){seen_path_epoch=path_epoch;nav_start=now;have=false;l=(PID){0};r=(PID){0};turning=false;}
   if(reset_request){s.x=s.y=0;s.h=PI/2;reset_request=0;s.state=0;have=false;vl_filtered=vr_filtered=0;speed_sum_l=speed_sum_r=0;speed_start=now;applied_l=applied_r=0;}
   if(stop_latch){have=false;osMessageQueueReset(Q_Path);if(s.state!=2)s.state=faults?3:0;}
   else{
    if(!have){have=osMessageQueueGet(Q_Path,&goal,0,0)==osOK;if(have)app_diag.path_taken++;}
    if(have&&reached_waypoint(goal,s)){
     if(goal.last){stop_latch=1;s.state=2;have=false;}
     else {have=osMessageQueueGet(Q_Path,&goal,0,0)==osOK;if(have)app_diag.path_taken++;}
    }
   }osMutexRelease(nav_mutex);
  }
  if(stop_latch||!have){board_stop();l=(PID){0};r=(PID){0};stall_l=stall_r=0;applied_l=applied_r=0;vl_filtered=vr_filtered=0;speed_sum_l=speed_sum_r=0;speed_start=now;}
  else{
   s.state=1;
   float limit=USE_SPEED_POT?MIN_SPEED_MPS+(MAX_SPEED_MPS-MIN_SPEED_MPS)*board_pot()/4095.0f:CRUISE_SPEED_MPS;
   float left,right;
   bool reverse=target_x==0 && target_y<0;
   float yaw_rate=imu_ready && now-imu_stamp<40?gyro_rate:(s.vr-s.vl)/WHEEL_BASE_M;
   route_wheels(goal,s,reverse,limit,yaw_rate,&turning,&left,&right);
   float ul=pid(&l,left-s.vl,dt,WHEEL_KP,WHEEL_KI,WHEEL_KD,.65f);
   float ur=pid(&r,right-s.vr,dt,WHEEL_KP,WHEEL_KI,WHEEL_KD,.65f);
   /* Static friction compensation follows the requested speed continuously. */
   ul+=clip(left/.08f,-1,1)*MOTOR_RUN_DUTY;
   ur+=clip(right/.08f,-1,1)*MOTOR_RUN_DUTY;
   /* Release the breakaway boost independently once each wheel is moving. */
   if(now-nav_start<MOTOR_KICK_MS && fabsf(left)>.025f && fabsf(s.vl)<.015f)
    ul=copysignf(MOTOR_KICK_DUTY,left);
   if(now-nav_start<MOTOR_KICK_MS && fabsf(right)>.025f && fabsf(s.vr)<.015f)
    ur=copysignf(MOTOR_KICK_DUTY,right);
   dbg_cmd_l=(int32_t)(left*1000);dbg_cmd_r=(int32_t)(right*1000);dbg_vl=(int32_t)(s.vl*1000);dbg_vr=(int32_t)(s.vr*1000);
   dbg_pid_l=(int32_t)(ul*1000);dbg_pid_r=(int32_t)(ur*1000);
   if(left>0 && right>0){ul=fmaxf(0,ul);ur=fmaxf(0,ur);}
   ul=clip(ul,-MOTOR_DUTY_LIMIT,MOTOR_DUTY_LIMIT);ur=clip(ur,-MOTOR_DUTY_LIMIT,MOTOR_DUTY_LIMIT);
   float slew=MOTOR_SLEW_PER_S*dt;
   applied_l+=clip(ul-applied_l,-slew,slew);applied_r+=clip(ur-applied_r,-slew,slew);
   dbg_applied_l=(int32_t)(applied_l*1000);dbg_applied_r=(int32_t)(applied_r*1000);
   stall_l=(fabsf(left)>.025f&&fabsf(s.vl)<.003f)?stall_l+dt:0;
   stall_r=(fabsf(right)>.025f&&fabsf(s.vr)<.003f)?stall_r+dt:0;
   if(stall_l>1.5f||stall_r>1.5f)fail(F_STALL);
   if(now-nav_start>120000)fail(F_TIMING);
   uint32_t motor_key=lock();if(!stop_latch)board_motor(applied_l*LEFT_MOTOR_SIGN*LEFT_MOTOR_TRIM,applied_r*RIGHT_MOTOR_SIGN*RIGHT_MOTOR_TRIM);unlock(motor_key);
  }
  s.fault=faults;uint32_t p=lock();pose=s;unlock(p);app_diag.control_cycles++;
  uint32_t elapsed=(us()-begin)/(SystemCoreClock/1000000u);if(elapsed>app_diag.control_us_max)app_diag.control_us_max=elapsed;
  period(&deadline,10,0);
 }
}
/* SSD1306 numeric font: 5 columns, 7 rows. */
static const uint8_t digits[10][5]={{62,81,73,69,62},{0,66,127,64,0},{66,97,81,73,70},{33,65,69,75,49},{24,20,18,127,16},{39,69,69,69,57},{60,74,73,73,48},{1,113,9,5,3},{54,73,73,73,54},{6,73,73,41,30}};
bool oled_command(uint8_t *cmd,uint16_t n){return HAL_I2C_Mem_Write(&hi2c2,OLED_ADDR,0,1,cmd,n,4)==HAL_OK;}
void oled_task(void *arg){
 (void)arg; if(!OLED_ENABLE){for(;;)osDelay(1000);}
 uint32_t deadline=osKernelGetTickCount();unsigned page=0;
 for(;;){observed(5);Pose s=snapshot();char text[22];uint8_t pixels[128]={0};
  switch(page){case 0:snprintf(text,sizeof text,"0 %ld",(long)s.state);break;
  case 1:snprintf(text,sizeof text,"1 %ld",(long)(s.x*1000));break;
  case 2:snprintf(text,sizeof text,"2 %ld",(long)(s.y*1000));break;
  case 3:snprintf(text,sizeof text,"3 %ld",(long)(s.h*180/PI));break;
  case 4:snprintf(text,sizeof text,"4 %lu",(unsigned long)s.fault);break;
  default:text[0]=0;break;}
  for(unsigned j=0;text[j]&&j<21;j++){if(text[j]>='0'&&text[j]<='9')memcpy(pixels+j*6,digits[text[j]-'0'],5);else if(text[j]=='-')memset(pixels+j*6,8,5);}
  /* Small transactions release mutex between chunks, bounding IMU blocking. */
  for(unsigned chunk=0;chunk<4;chunk++){
   if(i2c_take()){app_diag.oled_locks++;uint8_t pos[]={0x21,chunk*32,chunk*32+31,0x22,page,page};
    if(!oled_command(pos,sizeof pos)||HAL_I2C_Mem_Write(&hi2c2,OLED_ADDR,0x40,1,pixels+chunk*32,32,4)!=HAL_OK)app_diag.oled_errors++;
    osMutexRelease(i2c_mutex);
   }
  }page=(page+1)%8;period(&deadline,50,5);
 }
}
void telemetry_task(void *arg){
 (void)arg;uint32_t deadline=osKernelGetTickCount();unsigned sector=0;
 for(;;){observed(6);for(unsigned k=0;k<7;k++)if(threads[k])app_diag.stack_free_bytes[k]=osThreadGetStackSpace(threads[k]);if(!tx_busy){Pose s=snapshot();
   int n=snprintf((char*)tx_buffer,sizeof tx_buffer,"P,%lu,%ld,%ld,%ld,%lu,%lu,%ld,%ld,%lu,%lu,%lu,%lu,%lu,%lu\nL,%u",
    (unsigned long)osKernelGetTickCount(),(long)(s.x*1000),(long)(s.y*1000),(long)(s.h*1000),(unsigned long)s.state,(unsigned long)s.fault,
    (long)(target_x*1000),(long)(target_y*1000),(unsigned long)app_diag.imu_samples,(unsigned long)app_diag.lidar_points,
    (unsigned long)app_diag.lidar_drop,(unsigned long)app_diag.control_late,(unsigned long)app_diag.control_us_max,(unsigned long)app_diag.imu_missed,sector*36);
   for(unsigned i=0;i<36&&n>0&&(unsigned)n<sizeof tx_buffer-12;i++){
    unsigned angle=sector*36+i;
    uint32_t age=osKernelGetTickCount()-range_seen_ms[angle];
    unsigned distance=age<=RANGE_MAX_AGE_MS ? ranges[angle] : 0;
    n+=snprintf((char*)tx_buffer+n,sizeof tx_buffer-n,",%u",distance);
   }
   if(report_encoders&&n>0&&(unsigned)n<sizeof tx_buffer-64){
    int32_t left,right;
    uint32_t left_edges,right_edges;
    board_encoder_diagnostics(&left,&right,&left_edges,&right_edges);
    n+=snprintf((char*)tx_buffer+n,sizeof tx_buffer-n,"\nE,%lu,%ld,%ld,%lu,%lu",
                (unsigned long)osKernelGetTickCount(),(long)left,(long)right,
                (unsigned long)left_edges,(unsigned long)right_edges);
   }
   /* Twice per second, append RTOS counters to the regular telemetry. */
   if(report_encoders && sector%10==0 && n>0 && (unsigned)n<sizeof tx_buffer-240){
    n+=snprintf((char*)tx_buffer+n,sizeof tx_buffer-n,"\nD,%lu",(unsigned long)osKernelGetTickCount());
    for(unsigned k=0;k<7;k++)
     n+=snprintf((char*)tx_buffer+n,sizeof tx_buffer-n,",%lu",(unsigned long)app_diag.task_runs[k]);
    n+=snprintf((char*)tx_buffer+n,sizeof tx_buffer-n,",%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu",
                (unsigned long)app_diag.lidar_blocks,(unsigned long)app_diag.cmd_taken,
                (unsigned long)app_diag.path_sent,(unsigned long)app_diag.path_taken,
                (unsigned long)app_diag.imu_locks,(unsigned long)app_diag.oled_locks,
                (unsigned long)app_diag.i2c_wait_us_max,(unsigned long)app_diag.cmd_drop,
                (unsigned long)app_diag.path_overflow);
   }
   if(n>0&&(unsigned)n<sizeof tx_buffer-2){tx_buffer[n++]='\n';tx_busy=1;
    if(HAL_UART_Transmit_DMA(&huart3,tx_buffer,n)!=HAL_OK){tx_busy=0;app_diag.tx_drop++;}
   }sector=(sector+1)%10;
  }else app_diag.tx_drop++;
  period(&deadline,50,6);
 }
}
