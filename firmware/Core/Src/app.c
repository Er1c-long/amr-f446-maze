#include "board.h"
#include "app.h"
#include "app_config.h"
#include "lidar_footprint.h"
#include "navigation.h"
#include "pose_motion.h"
#include "straight_test.h"
#include "turn_test.h"
#include "wheel_start.h"
#include "cmsis_os2.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>

#define PI 3.14159265358979323846f
#define RX_SIZE 256u
#define PATH_CAP 64u
#define F_IMU 1u
#define F_UART 2u
#define F_TIMING 4u
#define F_STALL 8u
#define F_LIDAR 16u
#define F_ESTOP 32u
#define F_OBSTACLE 64u
/* Only control owns pose. All multi-field snapshots use a short IRQ lock. */
typedef struct { float x,y,h,vl,vr; uint32_t state,fault; float target_l,target_r; } Pose;
typedef struct { uint32_t kind,epoch; float x,y; } Cmd;
typedef enum { BENCH_RAW, BENCH_CRUISE, BENCH_STRAIGHT, BENCH_SPIN, BENCH_TURN, BENCH_REVERSE } BenchMode;
enum { CMD_SPIN_LEFT=14, CMD_SPIN_RIGHT, CMD_TURN_LEFT, CMD_TURN_RIGHT, CMD_REVERSE };
typedef struct { float x,y; uint32_t last; } Point;
typedef struct { uint32_t slot,half,sequence; } Block;
typedef struct { float i,prev; } PID;
AppDiagnostics app_diag;
osMessageQueueId_t Q_Lidar,Q_Cmd,Q_Path;
osSemaphoreId_t imu_sem;
osMutexId_t i2c_mutex,nav_mutex;
osThreadId_t rx_thread;
static osThreadId_t threads[7];
static uint32_t task_last[7];
static void observed(unsigned i){uint32_t now=osKernelGetTickCount();uint32_t gap=now-task_last[i];if(task_last[i]&&gap>app_diag.task_gap_ms_max[i])app_diag.task_gap_ms_max[i]=gap;task_last[i]=now;app_diag.task_runs[i]++;}
static Pose pose={0,0,PI/2,0,0,0,0};
static volatile uint32_t stop_epoch,stop_latch=1,reset_request,imu_ready,imu_stamp,lidar_stamp;
static volatile float gyro_rate;
static volatile uint32_t faults;
static uint8_t dma_rx[2*LIDAR_HALF];
static uint8_t blocks[LIDAR_POOL][LIDAR_HALF];
static volatile uint8_t block_used[LIDAR_POOL];
static uint32_t block_seq,path_epoch;
static uint8_t rx_byte,rx_ring[RX_SIZE];
static volatile uint32_t rx_head,rx_tail,tx_busy;
static uint16_t ranges[360],radar_revolution[360];
static uint32_t radar_tick;

/* Called for valid C1 samples only. Reserve zero for missing data.
   A return inside the bias is conservatively reported as very close. */
static uint16_t calibrated_range_mm(uint16_t distance_q2)
{
    unsigned raw_mm = distance_q2 / 4u;
    return raw_mm > LIDAR_RANGE_BIAS_MM ? raw_mm - LIDAR_RANGE_BIAS_MM : 1u;
}
static uint8_t tx_buffer[768];
static float target_x,target_y;
static osMessageQueueId_t Q_Scan;
static NavScan assembling,latest_scan;
static uint32_t scan_begin,scan_seq,scan_count;
static volatile uint32_t lidar_error_epoch,lidar_good_epoch,lidar_error_start;
static volatile uint32_t lidar_hal_error,bluetooth_hal_error;
static bool scan_started,scan_gap;
static volatile uint32_t armed,auto_mode,bench_until,bench_epoch,command_code,command_result;
static volatile float bench_left,bench_right;
static volatile BenchMode bench_mode;
static volatile float bench_heading,bench_turn_direction;
static uint32_t auto_epoch;
typedef struct {float v,w,cx,cy,ch;uint32_t tick,correction,correction_epoch,epoch,state,lidar_epoch;} Motion;
static Motion motion;
static NavStatus published_nav;
static volatile uint16_t key_adc,pot_adc;
static uint32_t correction_id;
static osThreadId_t imu_thread;
static volatile int32_t accel_mg[3],gyro_mrad[3];
static uint32_t scan_drops;
static float exit_x,exit_y;
static bool exit_configured;
static float reset_x,reset_y;
static void key_event(unsigned key);
/* Copy the producer timestamp before sampling the clock. A higher-priority
   producer may publish a tick later than the start of the control cycle. */
static uint32_t sample_age(uint32_t stamp){return osKernelGetTickCount()-stamp;}
static bool sensors_good(void){return imu_ready&&sample_age(imu_stamp)<50&&sample_age(lidar_stamp)<350&&lidar_good_epoch==lidar_error_epoch;}
enum { IMU_OK, IMU_MUTEX, IMU_BUS_BUSY, IMU_START, IMU_TIMEOUT, IMU_IRQ_ERROR, IMU_STALE };
static volatile uint32_t imu_fault_reason,imu_fault_hal;

static bool moving(void){return auto_mode||(!stop_latch)||bench_until;}
/* GOTO and the maze navigator are ground modes. The wheel bench is not. */
static bool ground_motion_current(uint32_t epoch){
 return armed && stop_epoch==epoch && (!stop_latch || (auto_mode && auto_epoch==epoch));
}
static float wrap(float a);
static volatile uint32_t pose_origin_epoch;
static void publish_scan(uint32_t now,uint32_t receiver_epoch,unsigned first_angle){
 static uint32_t begin_epoch;
 uint32_t irq=__get_PRIMASK();__disable_irq();Pose end=pose;uint32_t epoch=pose_origin_epoch;__set_PRIMASK(irq);
 if(scan_started&&begin_epoch==epoch&&!scan_gap&&scan_count>=100&&now-scan_begin>=30&&now-scan_begin<=500){
  NavPose *p=&assembling.pose;
  assembling.sweep=(NavPose){end.x-p->x,end.y-p->y,wrap(end.h-p->h)};
  p->x=.5f*(p->x+end.x);p->y=.5f*(p->y+end.y);p->h=wrap(p->h+.5f*wrap(end.h-p->h));
  assembling.tick=now;assembling.sequence=++scan_seq;assembling.origin_epoch=epoch;
  assembling.lidar_epoch=receiver_epoch;
  irq=__get_PRIMASK();__disable_irq();
  memcpy(radar_revolution,assembling.mm,sizeof radar_revolution);radar_tick=now;
  __set_PRIMASK(irq);
  if(osMessageQueuePut(Q_Scan,&assembling,0,0)!=osOK)scan_drops++;
 }
 memset(assembling.mm,0,sizeof assembling.mm);scan_started=true;scan_gap=false;scan_count=0;scan_begin=now;
 begin_epoch=epoch;assembling.first_angle=first_angle;assembling.pose=(NavPose){end.x,end.y,end.h};
}
static uint32_t us(void){return DWT->CYCCNT;}
static uint32_t lock(void){uint32_t p=__get_PRIMASK();__disable_irq();return p;}
static void unlock(uint32_t p){__set_PRIMASK(p);}
static float clip(float x,float a,float b){return x<a?a:x>b?b:x;}
static float wrap(float a){while(a>PI)a-=2*PI;while(a<-PI)a+=2*PI;return a;}
static Pose snapshot(void){uint32_t p=lock();Pose s=pose;unlock(p);return s;}
static void fail(uint32_t f){uint32_t p=lock();faults|=f;stop_latch=1;armed=0;bench_until=0;auto_mode=0;stop_epoch++;board_stop();unlock(p);}
static void fail_imu(uint32_t reason,uint32_t hal_error){
 uint32_t irq=lock();
 if(!(faults&F_IMU)){imu_fault_reason=reason;imu_fault_hal=hal_error;}
 fail(F_IMU);
 unlock(irq);
}
static void stop_now(void){uint32_t p=lock();stop_latch=1;armed=0;bench_until=0;auto_mode=0;stop_epoch++;board_stop();unlock(p);}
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
static bool regwrite(uint8_t reg,uint8_t value){return HAL_I2C_Mem_Write(&hi2c2,MPU_ADDR,reg,1,&value,1,4)==HAL_OK;}
static int16_t be16(const uint8_t *b){return (int16_t)((uint16_t)b[0]<<8|b[1]);}
void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *h){if(h==&hi2c2&&imu_thread)osThreadFlagsSet(imu_thread,2);}
void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *h){if(h==&hi2c2&&imu_thread)osThreadFlagsSet(imu_thread,4);}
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

/* An MCU-only reset can interrupt the powered MPU mid-byte. While owning
   the I2C mutex, let the slave finish its byte and issue a STOP. */
static void recover_imu_bus(void){
 HAL_I2C_DeInit(&hi2c2);
 GPIO_InitTypeDef pin={0};
 pin.Mode=GPIO_MODE_OUTPUT_OD;pin.Pull=GPIO_PULLUP;pin.Speed=GPIO_SPEED_FREQ_LOW;
 HAL_GPIO_WritePin(GPIOB,GPIO_PIN_10,GPIO_PIN_SET);
 HAL_GPIO_WritePin(GPIOC,GPIO_PIN_12,GPIO_PIN_SET);
 pin.Pin=GPIO_PIN_10;HAL_GPIO_Init(GPIOB,&pin);
 pin.Pin=GPIO_PIN_12;HAL_GPIO_Init(GPIOC,&pin);
 for(unsigned n=0;n<9 && HAL_GPIO_ReadPin(GPIOC,GPIO_PIN_12)==GPIO_PIN_RESET;n++){
  HAL_GPIO_WritePin(GPIOB,GPIO_PIN_10,GPIO_PIN_RESET);osDelay(1);
  HAL_GPIO_WritePin(GPIOB,GPIO_PIN_10,GPIO_PIN_SET);osDelay(1);
 }
 HAL_GPIO_WritePin(GPIOB,GPIO_PIN_10,GPIO_PIN_RESET);
 HAL_GPIO_WritePin(GPIOC,GPIO_PIN_12,GPIO_PIN_RESET);osDelay(1);
 HAL_GPIO_WritePin(GPIOB,GPIO_PIN_10,GPIO_PIN_SET);osDelay(1);
 HAL_GPIO_WritePin(GPIOC,GPIO_PIN_12,GPIO_PIN_SET);osDelay(1);
 pin.Mode=GPIO_MODE_AF_OD;pin.Speed=GPIO_SPEED_FREQ_VERY_HIGH;
 pin.Pin=GPIO_PIN_10;pin.Alternate=GPIO_AF4_I2C2;HAL_GPIO_Init(GPIOB,&pin);
 pin.Pin=GPIO_PIN_12;pin.Alternate=GPIO_AF4_I2C2;HAL_GPIO_Init(GPIOC,&pin);
 HAL_I2C_Init(&hi2c2);
}
static void imu_task(void *arg){
 (void)arg;imu_thread=osThreadGetId();osDelay(100);uint8_t id=0;
 bool ok=false;
 while(!ok){
  if(i2c_take()){
   ok=HAL_I2C_Mem_Read(&hi2c2,MPU_ADDR,0x75,1,&id,1,4)==HAL_OK && id==0x70 &&
      regwrite(0x6B,0x01)&&regwrite(0x1A,0x03)&&regwrite(0x19,9)&&regwrite(0x1B,0)&&regwrite(0x1C,0);
   if(!ok)recover_imu_bus();
   osMutexRelease(i2c_mutex);
  }
  if(!ok){app_diag.imu_errors++;osDelay(250);}
 }
 GyroCalibration cal={0};float bias=0;
 for(;;){
  osSemaphoreAcquire(imu_sem,osWaitForever);observed(1);uint32_t t=us();uint8_t b[14];
  uint32_t issue=IMU_MUTEX,hal_error=0;
  if(i2c_take()){
   issue=IMU_OK;
   osThreadFlagsClear(6);
   /* The HAL otherwise busy-waits in this high-priority task. */
   if(__HAL_I2C_GET_FLAG(&hi2c2,I2C_FLAG_BUSY))issue=IMU_BUS_BUSY;
   else if(HAL_I2C_Mem_Read_IT(&hi2c2,MPU_ADDR,0x3B,1,b,14)!=HAL_OK)issue=IMU_START;
   else{
    uint32_t flags=osThreadFlagsWait(6,osFlagsWaitAny,5);
    if(flags==osFlagsErrorTimeout)issue=IMU_TIMEOUT;
    else if(flags!=2)issue=IMU_IRQ_ERROR;
   }
   if(issue!=IMU_OK){
    hal_error=HAL_I2C_GetError(&hi2c2);
    HAL_I2C_DeInit(&hi2c2);
    bool reset_ok=HAL_I2C_Init(&hi2c2)==HAL_OK;
    /* Retry one transient bus/arbitration error while the last gyro sample
       is fresh. Only a complete new burst can refresh the sample timestamp. */
    if(reset_ok && issue==IMU_IRQ_ERROR && imu_ready && sample_age(imu_stamp)<30 &&
       (hal_error==HAL_I2C_ERROR_BERR || hal_error==HAL_I2C_ERROR_ARLO) &&
       !__HAL_I2C_GET_FLAG(&hi2c2,I2C_FLAG_BUSY) &&
       HAL_I2C_Mem_Read(&hi2c2,MPU_ADDR,0x3B,1,b,sizeof b,4)==HAL_OK &&
       sample_age(imu_stamp)<50){
     app_diag.imu_errors++;issue=IMU_OK;
    }else if(moving()&&!bench_until)fail_imu(issue,hal_error);
   }
   osMutexRelease(i2c_mutex);
  }else if(moving()&&!bench_until)fail_imu(issue,0);
  if(issue!=IMU_OK){cal.samples=0;app_diag.imu_errors++;continue;}
  float gyro[3];
  for(unsigned i=0;i<3;i++)gyro[i]=be16(b+8+2*i)*(PI/(180.0f*131.0f))*GYRO_Z_SIGN;
  bool ready=imu_ready || gyro_cal_sample(&cal,gyro,b,&bias);
  float yaw=gyro[0]*yaw_axis[0]+gyro[1]*yaw_axis[1]+gyro[2]*yaw_axis[2];

  for(unsigned i=0;i<3;i++){accel_mg[i]=(int32_t)(be16(b+i*2)*1000.0f/16384.0f);gyro_mrad[i]=(int32_t)(be16(b+8+i*2)*1000.0f/131*PI/180);}
  gyro_rate=ready ? yaw-bias : 0.0f;imu_ready=ready;imu_stamp=osKernelGetTickCount();app_diag.imu_samples++;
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
/* A running C1 may already be streaming when the host joins. Track all five
   byte alignments: a single packet's flag bits alone are too weak to sync. */
typedef struct {unsigned angle,run;} LidarSyncLane;
static bool lidar_stream_sync(LidarSyncLane *lane,const uint8_t *node){
 unsigned angle=(node[1]>>1)|((unsigned)node[2]<<7);
 if(((node[0]^(node[0]>>1))&1)==0 || !(node[1]&1) || angle>=360u*64u){
  lane->run=0;return false;
 }
 unsigned advance=(angle+360u*64u-lane->angle)%(360u*64u);
 lane->run=(lane->run && advance>0 && advance<=6u*64u)?lane->run+1:1;
 lane->angle=angle;
 return lane->run>=12;
}
static void lidar_task(void *arg){
 (void)arg;uint8_t cmd[]={0xA5,0x20},stop[]={0xA5,0x25};
 uint32_t receiver_epoch=lidar_error_epoch;
 /* Stop any scan retained across MCU reset, drain old UART data, then expect descriptor. */
 if(HAL_UART_Transmit(&huart1,stop,2,20)!=HAL_OK)app_diag.uart_errors++;
 osDelay(30);__HAL_UART_CLEAR_OREFLAG(&huart1);
 if(HAL_UART_Receive_DMA(&huart1,dma_rx,sizeof dma_rx)!=HAL_OK || HAL_UART_Transmit(&huart1,cmd,2,20)!=HAL_OK)app_diag.uart_errors++;
 uint8_t frame[5];unsigned used=0;uint32_t expect=0;
 const uint8_t descriptor[7]={0xA5,0x5A,0x05,0x00,0x00,0x40,0x81};
 unsigned descriptor_used=0,sync_bytes=0,lane_index=0;bool scan_ready=false;
 LidarSyncLane lanes[5]={0};
 uint32_t handshake=osKernelGetTickCount();
 for(;;){
  if(receiver_epoch!=lidar_error_epoch || (!scan_ready && osKernelGetTickCount()-handshake>=1500)){
   receiver_epoch=lidar_error_epoch;
   HAL_UART_Transmit(&huart1,stop,2,20);osDelay(50);
   HAL_UART_AbortReceive(&huart1);
   scan_started=false;scan_count=0;scan_gap=false;
   memset(ranges,0,sizeof ranges);memset(assembling.mm,0,sizeof assembling.mm);
   Block stale;
   while(osMessageQueueGet(Q_Lidar,&stale,0,0)==osOK)block_used[stale.slot]=0;
   __HAL_UART_CLEAR_OREFLAG(&huart1);descriptor_used=used=sync_bytes=lane_index=0;memset(lanes,0,sizeof lanes);
   if(HAL_UART_Receive_DMA(&huart1,dma_rx,sizeof dma_rx)!=HAL_OK ||
      HAL_UART_Transmit(&huart1,cmd,2,20)!=HAL_OK)app_diag.uart_errors++;
   scan_ready=false;expect=block_seq;handshake=osKernelGetTickCount();
  }
  Block d;if(osMessageQueueGet(Q_Lidar,&d,0,25)!=osOK)continue;
  observed(2);uint32_t t=us();
  if(d.sequence!=expect){used=descriptor_used=sync_bytes=lane_index=0;memset(lanes,0,sizeof lanes);scan_gap=true;scan_ready=false;handshake=osKernelGetTickCount();}
  expect=d.sequence+1;
  for(unsigned k=0;k<LIDAR_HALF;k++){
   uint8_t byte=blocks[d.slot][k];
   if(!scan_ready){
    if(byte==descriptor[descriptor_used]){descriptor_used++;if(descriptor_used==7)scan_ready=true;}
    else descriptor_used=byte==0xA5?1:0;
    if(!scan_ready){
     if(sync_bytes==5){memmove(frame,frame+1,4);sync_bytes=4;}
     frame[sync_bytes++]=byte;
     if(sync_bytes==5 && lidar_stream_sync(&lanes[lane_index],frame))scan_ready=true;
     lane_index=(lane_index+1)%5;
    }
    continue;
   }
   frame[used++]=byte;if(used<5)continue;
   if(((frame[0]^(frame[0]>>1))&1) && (frame[1]&1)){
    uint16_t aq=(frame[1]>>1)|((uint16_t)frame[2]<<7),dq=frame[3]|((uint16_t)frame[4]<<8);
    if((frame[0]&1u) && aq<23040)publish_scan(osKernelGetTickCount(),receiver_epoch,((aq+32)/64)%360);
    if(aq<23040 && dq>=200 && (frame[0]>>2)>0){
     unsigned a=(aq+32)/64;if(a==360)a=0;
     uint16_t distance_mm = calibrated_range_mm(dq);
     if(lidar_self_echo(a,distance_mm))distance_mm=0;
     ranges[a] = distance_mm;
     assembling.mm[a] = distance_mm;
     scan_count++;app_diag.lidar_points++;lidar_stamp=osKernelGetTickCount();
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
void HAL_UART_ErrorCallback(UART_HandleTypeDef *h){
 app_diag.uart_errors++;
 if(h==&huart1){
  lidar_hal_error=HAL_UART_GetError(h);
  if(lidar_good_epoch==lidar_error_epoch)lidar_error_start=osKernelGetTickCount();
  lidar_error_epoch++;
 }else{
  bluetooth_hal_error=HAL_UART_GetError(h);fail(F_UART);
  if(h==&huart3 && h->RxState==HAL_UART_STATE_READY)
   (void)HAL_UART_Receive_IT(h,&rx_byte,1);
 }
}
static bool pair(const char *line,const char *prefix,float *x,float *y){
 size_t n=strlen(prefix);if(strncmp(line,prefix,n))return false;
 char *end;const char *p=line+n;*x=strtof(p,&end);if(end==p||*end!=' ')return false;
 p=end;*y=strtof(p,&end);if(end==p)return false;
 while(*end==' ')end++;
 return !*end&&isfinite(*x)&&isfinite(*y);
}
static void parse(char *line){
 Cmd c={0};c.epoch=stop_epoch;
 if(!strcmp(line,"STOP")){stop_now();c.kind=2;c.epoch=stop_epoch;}
 else if(!strcmp(line,"RESET"))c.kind=3;
 else if(!strcmp(line,"ARM"))c.kind=4;
 else if(!strcmp(line,"TEST REVERSE"))c.kind=CMD_REVERSE;
 else if(!strcmp(line,"TEST CRUISE"))c.kind=12;
 else if(!strcmp(line,"TEST STRAIGHT"))c.kind=13;
 else if(!strcmp(line,"TEST SPIN LEFT")){c.kind=CMD_SPIN_LEFT;c.x=1;}
 else if(!strcmp(line,"TEST SPIN RIGHT")){c.kind=CMD_SPIN_RIGHT;c.x=-1;}
 else if(!strcmp(line,"TEST TURN LEFT")){c.kind=CMD_TURN_LEFT;c.x=1;}
 else if(!strcmp(line,"TEST TURN RIGHT")){c.kind=CMD_TURN_RIGHT;c.x=-1;}
 else if(!strcmp(line,"START"))c.kind=5;
 else if(!strcmp(line,"RETURN"))c.kind=6;
 else if(!strcmp(line,"CLEAR"))c.kind=7;
 else if(!strcmp(line,"MODE"))c.kind=10;
 else if(pair(line,"GOTO ",&c.x,&c.y)){
  if(fabsf(c.x)>2||fabsf(c.y)>2)goto bad;
  c.kind=1;
 }else if(pair(line,"HOME ",&c.x,&c.y)||pair(line,"GOAL ",&c.x,&c.y)){
  if(c.x<0||c.x>4||c.y<0||c.y>4||floorf(c.x)!=c.x||floorf(c.y)!=c.y)goto bad;
  c.kind=line[0]=='H'?19:8;
  c.x=(c.x+.5f)*.70f;c.y=(c.y+.5f)*.70f;
 }else if(pair(line,"EXIT ",&c.x,&c.y)){
  if(c.x<0||c.y<0||c.x>3.5f||c.y>3.5f)goto bad;
  c.kind=8;
 }else if(pair(line,"TEST ",&c.x,&c.y)){
  if(fabsf(c.x)>.20f||fabsf(c.y)>.20f)goto bad;
  c.kind=9;
 }else if(!strcmp(line,"JOG LEFT") || !strcmp(line,"JOG RIGHT")){
  /* One forward breakaway pulse, using the calibrated wheel's starting duty. */
  if(!strcmp(line,"JOG LEFT"))c.x=MOTOR_KICK_DUTY*LEFT_MOTOR_TRIM;
  else c.y=MOTOR_KICK_DUTY*RIGHT_MOTOR_TRIM;
  c.kind=11;
 }else goto bad;
 if(osMessageQueuePut(Q_Cmd,&c,0,0)!=osOK){app_diag.cmd_drop++;if(c.kind!=2)fail(F_UART);}return;
 bad:app_diag.invalid_commands++;command_result=2;
}
static void key_event(unsigned key){
 if(key==1)parse("STOP");
 else if(key==2)parse("START");
 else if(key==3)parse("RETURN");
 else if(key==4)parse("MODE");
}
static void rx_task(void *arg){
 (void)arg;char line[80];unsigned n=0;bool discard=false;
 if(HAL_UART_Receive_IT(&huart3,&rx_byte,1)!=HAL_OK)fail(F_UART);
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
 for(unsigned i=1;i<=steps;i++){if(*n==PATH_CAP)return false;float a=(float)i/steps;p[*n]=(Point){x0+a*(x1-x0),y0+a*(y1-y0),0};(*n)++;}return true;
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
static void planner_task(void *arg){
 (void)arg;Point points[PATH_CAP];uint32_t last_plan=0;nav_reset();
 for(;;){
  Cmd c={0};osStatus_t event=osMessageQueueGet(Q_Cmd,&c,0,20);observed(4);
  osMutexAcquire(nav_mutex,osWaitForever);
  uint32_t now=osKernelGetTickCount();Pose s=snapshot();
  if(event==osOK){
   command_code=c.kind;command_result=1; /* 1 accepted; 2 rejected. */
   if(c.kind==2){nav_stop();osMessageQueueReset(Q_Path);}
   else if(c.epoch!=stop_epoch){command_result=2;}
   else if(c.kind==4){if(MOTOR_ENABLE&&!faults&&!board_estop()&&!moving())armed=1;else command_result=2;}
   else if(c.kind==3||c.kind==7||c.kind==19){
    if(!moving()&&fabsf(s.vl)<.01f&&fabsf(s.vr)<.01f){reset_x=c.x;reset_y=c.y;reset_request=1;exit_configured=false;if(c.kind==19)nav_reset_maze();else nav_reset();osMessageQueueReset(Q_Path);osMessageQueueReset(Q_Scan);}
    else command_result=2;
   }else if(c.kind==8){if(!moving()){exit_x=c.x;exit_y=c.y;exit_configured=true;}else command_result=2;}
   else if(c.kind==10){if(!moving()){auto_mode=0;nav_stop();}else command_result=2;}
   else if(c.kind==9||(c.kind>=11&&c.kind<=CMD_REVERSE)){
    BenchMode mode=BENCH_RAW;
    uint32_t duration=c.kind==11?MOTOR_KICK_MS:800u;
    switch(c.kind){
     case CMD_REVERSE: mode=BENCH_REVERSE;duration=TURN_TEST_BENCH_MS;break;
     case 12: mode=BENCH_CRUISE;duration=2500u;break;
     case 13: mode=BENCH_STRAIGHT;duration=2500u;break;
     case CMD_SPIN_LEFT: case CMD_SPIN_RIGHT: mode=BENCH_SPIN;duration=TURN_TEST_BENCH_MS;break;
     case CMD_TURN_LEFT: case CMD_TURN_RIGHT: mode=BENCH_TURN;duration=TURN_TEST_LIMIT_MS;break;
    }
    bool require_rest=mode==BENCH_SPIN||mode==BENCH_TURN||mode==BENCH_REVERSE;
    if(armed&&!faults&&!moving()&&(mode==BENCH_RAW||sensors_good())&&
       (!require_rest||(fabsf(s.vl)<.005f&&fabsf(s.vr)<.005f))){
     uint32_t k=lock();
     if(c.epoch==stop_epoch&&armed){
      bench_left=c.x;bench_right=c.y;bench_epoch=c.epoch;bench_mode=mode;
      bench_turn_direction=c.x;
      bench_heading=mode==BENCH_TURN?wrap(s.h+c.x*TURN_TEST_ANGLE_RAD):s.h;
      if(mode!=BENCH_RAW)path_epoch++;
      bench_until=now+duration;
     }else command_result=2;
     unlock(k);
    }else command_result=2;
   }else if(c.kind==5||c.kind==6){
    bool ready=sensors_good();
    if(armed&&!faults&&ready&&!bench_until&&stop_latch){
     NavPose np={s.x,s.y,s.h};bool ok;
     if(reset_request)ok=false;
     else if(c.kind==6 && nav_status.state==NAV_AT_EXIT){nav_exit_handoff(now,s.vl,s.vr);ok=nav_status.state==NAV_RETURN;}
     else if(c.kind==6)ok=nav_return(now);
     else if(exit_configured)ok=nav_start(np,exit_x,exit_y,now);
     else ok=false;
     uint32_t k=lock();if(ok&&c.epoch==stop_epoch&&armed){auto_epoch=c.epoch;motion.tick=now;motion.v=motion.w=0;motion.epoch=c.epoch;motion.state=nav_status.state;auto_mode=1;path_epoch++;}else{command_result=2;}unlock(k);
    }else command_result=2;
   }else if(c.kind==1){
    if(!armed||!CALIBRATION_CONFIRMED||moving()||faults||!sensors_good()||hypotf(s.x,s.y)>POSITION_TOL_M)command_result=2;
    else{unsigned n=0;float j=clip(c.y,-.70f,.70f);
     bool ok=segment(points,&n,s.x,s.y,0,j)&&segment(points,&n,0,j,c.x,j)&&segment(points,&n,c.x,j,c.x,c.y);
     if(ok&&n){points[n-1].last=1;osMessageQueueReset(Q_Path);
      for(unsigned k=0;k<n;k++)if(osMessageQueuePut(Q_Path,&points[k],0,0)!=osOK)ok=false;
      if(ok){path_epoch++;target_x=c.x;target_y=c.y;uint32_t key=lock();if(c.epoch==stop_epoch&&armed&&!faults)stop_latch=0;unlock(key);}else command_result=2;
     }else command_result=2;
    }
   }
   if(command_result==2)app_diag.invalid_commands++;
  }
  bool got=osMessageQueueGet(Q_Scan,&latest_scan,0,0)==osOK;
  if(got){
   /* The pose travels with the scan, referenced to the middle of the revolution. */
    if(!reset_request&&latest_scan.lidar_epoch==lidar_error_epoch&&
       latest_scan.origin_epoch==pose_origin_epoch&&sample_age(latest_scan.tick)<250){
     s=snapshot();
     uint32_t scan_epoch=stop_epoch;
     bool refine_pose=ground_motion_current(scan_epoch)&&wheels_moving(s.vl,s.vr);
     uint32_t old_scan_count=nav_status.scans;
     nav_scan(&latest_scan,refine_pose);
     if(nav_status.scans!=old_scan_count)lidar_good_epoch=latest_scan.lidar_epoch;
     if(nav_status.correction_valid){
      uint32_t k=lock();
      if(ground_motion_current(scan_epoch)){
       motion.cx=nav_status.correction_x;motion.cy=nav_status.correction_y;motion.ch=nav_status.correction_h;
       motion.correction_epoch=scan_epoch;motion.correction=++correction_id;
      }
      unlock(k);
     }
   }
  }
  if(!auto_mode&&nav_active())nav_stop();
  now=osKernelGetTickCount();
  if(auto_mode&&now-last_plan>=100){
   last_plan=now;s=snapshot();nav_exit_handoff(now,s.vl,s.vr);
   nav_step_measured((NavPose){s.x,s.y,s.h},now,NAV_OUTBOUND_MAX_MPS,.5f*(s.vl+s.vr));
   uint32_t k=lock();motion.v=nav_status.v;motion.w=nav_status.w;motion.tick=now;motion.epoch=auto_epoch;motion.state=nav_status.state;motion.lidar_epoch=lidar_good_epoch;unlock(k);
   target_x=nav_status.goal_x;target_y=nav_status.goal_y;
   if(nav_status.state==NAV_BLOCKED)fail(F_OBSTACLE);
   else if(nav_status.state==NAV_DONE){auto_mode=0;armed=0;board_stop();}
  }
  published_nav=nav_status;
  osMutexRelease(nav_mutex);
 }
}
static void control_task(void *arg){
 IdleTurn idle_turn={0};
 WheelStart left_start={0},right_start={0};
 (void)arg;board_start_io();uint32_t deadline=osKernelGetTickCount(),previous=deadline;
 int32_t oldl=0,oldr=0;board_encoder_snapshot(&oldl,&oldr);uint32_t speed_start=deadline;
 float speed_sum_l=0,speed_sum_r=0,vl_filtered=0,vr_filtered=0,applied_l=0,applied_r=0;
 Point goal={0};uint32_t seen_correction=0,key_previous=0,key_count=0,key_sent=0;uint32_t seen_path_epoch=0;bool have=false;PID l={0},r={0},heading={0};float stall_l=0,stall_r=0;uint32_t nav_start=0;
 uint32_t turn_stable_since=0,airborne_last_tick=0;
 bool airborne_recent=false,launch_pending=true;
 for(;;){observed(0);uint32_t begin=us(),now=osKernelGetTickCount();float dt=(now-previous)*0.001f;if(dt<=0)dt=.01f;previous=now;
  int32_t nl,nr;board_encoder_snapshot(&nl,&nr);
  float dl=LEFT_ENCODER_SIGN*(int32_t)((uint32_t)nl-(uint32_t)oldl)*2*PI*WHEEL_RADIUS_M/ENCODER_COUNTS_PER_REV;
  float dr=RIGHT_ENCODER_SIGN*(int32_t)((uint32_t)nr-(uint32_t)oldr)*2*PI*WHEEL_RADIUS_M/ENCODER_COUNTS_PER_REV;oldl=nl;oldr=nr;
  /* With B stuck, A edges alone cannot give left wheel direction. While
     driving, cap suspect travel using the differential-drive relationship. */
  /* On the stand body yaw cannot reveal wheel direction. With left B
     stuck, use measured right direction only during the paired bench test
     and its coast. Keep raw hardware counts available in D telemetry. */
  bool paired_mode=bench_mode==BENCH_SPIN || bench_mode==BENCH_REVERSE;
  if(paired_mode && armed && bench_until && bench_epoch==stop_epoch){
   airborne_last_tick=now;
   airborne_recent=true;
  }
  if(!paired_mode || !stop_latch || auto_mode || now-airborne_last_tick>300)airborne_recent=false;
  if(airborne_recent && board_left_phase_stuck()){
   float reference=dr!=0 ? dr : vr_filtered;
   if(bench_mode==BENCH_SPIN)reference=-reference;
   dl=reference==0 ? 0 : copysignf(fabsf(dl),reference);
  }else if(!airborne_recent && dl!=0.0f && board_left_phase_stuck() && imu_ready && sample_age(imu_stamp)<40){
   /* At a slow push the two wheels can pulse in adjacent control cycles. */
   float right_reference=dr;
   if(right_reference==0.0f)right_reference=vr_filtered*dt;
   float expected_left=right_reference-WHEEL_BASE_M*gyro_rate*dt;
   const float half_count=PI*WHEEL_RADIUS_M/ENCODER_COUNTS_PER_REV;
   if(moving()){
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
   bool origin_changed=false;
   Pose s=snapshot();s.target_l=s.target_r=0;Motion m;uint32_t mk=lock();m=motion;
   bool correction_current=ground_motion_current(m.correction_epoch);
   unlock(mk);
   if(m.correction!=seen_correction){
    seen_correction=m.correction;
    if(correction_current&&wheels_moving(vl_filtered,vr_filtered)){
     s.x+=m.cx;s.y+=m.cy;s.h=wrap(s.h+m.ch);
    }
   }
  float dh=heading_increment(&idle_turn,dl,dr,gyro_rate,dt,imu_ready&&sample_age(imu_stamp)<40,
                             moving(),wheels_moving(vl_filtered,vr_filtered));
  float ds=(dl+dr)*.5f;
  if(auto_mode&&armed&&board_left_phase_stuck()&&imu_ready&&sample_age(imu_stamp)<40){
   dh=gyro_rate*dt;
   ds=(dl!=0||dr!=0||wheels_moving(vl_filtered,vr_filtered))?axle_travel_from_right(dr,dh):0;
  }
  s.x+=ds*cosf(s.h+dh*.5f);s.y+=ds*sinf(s.h+dh*.5f);s.h=wrap(s.h+dh);s.vl=vl_filtered;s.vr=vr_filtered;
  pot_adc=board_pot();key_adc=board_keys_adc();
  /* Four independent buttons: 10k pull-up; to GND via 0, 3.3k, 10k, 33k. */
  unsigned key=key_adc<250?1:key_adc>850&&key_adc<1200?2:key_adc>1850&&key_adc<2250?3:key_adc>2900&&key_adc<3400?4:0;
  if(key==key_previous){if(key_count<4)key_count++;}else{key_previous=key;key_count=0;}
  if(key_count>=3&&key!=key_sent){key_sent=key;if(key)key_event(key);}
  if(board_estop())fail(F_ESTOP);
  if(!stop_latch||auto_mode){
   if(sample_age(imu_stamp)>50)fail_imu(IMU_STALE,0);
   if(sample_age(lidar_stamp)>500||
      (lidar_error_epoch!=lidar_good_epoch&&sample_age(lidar_error_start)>500))fail(F_LIDAR);
   if(dt>.03f)fail(F_TIMING);
  }
  if(osMutexAcquire(nav_mutex,0)==osOK){
   if(seen_path_epoch!=path_epoch){seen_path_epoch=path_epoch;nav_start=now;have=false;l=(PID){0};r=(PID){0};heading=(PID){0};}
   if(reset_request){s.x=reset_x;s.y=reset_y;s.h=PI/2;idle_turn=(IdleTurn){0};reset_request=0;origin_changed=true;s.state=0;have=false;/* Faults require physical reset. */}
   if(stop_latch){have=false;osMessageQueueReset(Q_Path);if(s.state!=2)s.state=faults?3:0;}
   else{
    if(!have)have=osMessageQueueGet(Q_Path,&goal,0,0)==osOK;
    if(have&&hypotf(goal.x-s.x,goal.y-s.y)<POSITION_TOL_M){
     if(goal.last){stop_latch=1;s.state=2;have=false;}
     else have=osMessageQueueGet(Q_Path,&goal,0,0)==osOK;
    }
   }osMutexRelease(nav_mutex);
  }
  bool autonomous=auto_mode&&armed&&auto_epoch==stop_epoch;
  if(!autonomous){launch_pending=true;left_start.direction=0;right_start.direction=0;}
  bool bench=bench_until&&armed&&bench_epoch==stop_epoch;
  BenchMode mode=bench_mode;
  float turn_rate=0;
  bool turn_done=false;
  if(bench&&mode==BENCH_TURN){
   float error=wrap(bench_heading-s.h);
   turn_rate=turn_test_omega(error,gyro_rate);
   if(sensors_good()&&turn_test_settled(error,gyro_rate,s.vl,s.vr)){
    if(!turn_stable_since)turn_stable_since=now;
    turn_done=now-turn_stable_since>=TURN_TEST_SETTLE_MS;
   }else turn_stable_since=0;
  }else turn_stable_since=0;
  if(bench&&((int32_t)(bench_until-now)<=0||turn_done)){
   if(mode==BENCH_TURN&&!turn_done)fail(F_TIMING);
   else{bench_until=0;armed=0;board_stop();}
   bench=false;s.state=0;
  }
  if(bench&&mode!=BENCH_RAW&&!sensors_good()){
   if(mode==BENCH_TURN||mode==BENCH_SPIN){
    if(!imu_ready||sample_age(imu_stamp)>=50)fail_imu(IMU_STALE,0);else fail(F_LIDAR);
   }
   else stop_now();
   bench=false;s.state=0;
  }
  bool closed_loop=bench&&mode!=BENCH_RAW;
  if(bench&&!closed_loop){
   uint32_t k=lock();if(armed&&bench_epoch==stop_epoch)board_motor(bench_left*LEFT_MOTOR_SIGN,bench_right*RIGHT_MOTOR_SIGN);unlock(k);s.state=1;
  }else if(!closed_loop&&!autonomous&&(stop_latch||!have)){board_stop();l=(PID){0};r=(PID){0};heading=(PID){0};stall_l=stall_r=0;applied_l=applied_r=0;}
  else{
   s.state=1;float distance=hypotf(goal.x-s.x,goal.y-s.y),e=wrap(atan2f(goal.y-s.y,goal.x-s.x)-s.h);
   float w=pid(&heading,e,dt,HEADING_KP,HEADING_KI,HEADING_KD,MAX_OMEGA_RADPS);
   float v=fabsf(e)>.35f?0:clip(distance,0,MAX_SPEED_MPS);
   if(closed_loop){
    v=MAX_SPEED_MPS;w=0;
    if(mode==BENCH_REVERSE){
     v=-.065f;
    }else if(mode==BENCH_STRAIGHT){
     w=straight_yaw_command(wrap(bench_heading-s.h),gyro_rate);
     v=straight_speed_command(w);
    }else if(mode==BENCH_SPIN||mode==BENCH_TURN){
     v=0;
     w=mode==BENCH_SPIN?bench_turn_direction*TURN_TEST_MAX_OMEGA:turn_rate;
    }
   }
   else if(autonomous){v=m.v;w=m.w;if(m.epoch!=stop_epoch||sample_age(m.tick)>NAV_COMMAND_TIMEOUT_MS){v=w=0;if(sample_age(m.tick)>1000)fail(F_TIMING);}}
   else{
    /* Day4 open-space route still has a fresh-scan forward stop guard. */
    for(unsigned i=0;i<360;i++){float a=LIDAR_YAW_RAD+LIDAR_ANGLE_SIGN*i*PI/180;
     if(ranges[i]&&fabsf(wrap(a))<.45f&&ranges[i]*.001f<ROBOT_RADIUS_M+.10f&&v>0){fail(F_OBSTACLE);v=w=0;break;}}
   }
   if(lidar_error_epoch!=lidar_good_epoch||(autonomous&&m.lidar_epoch!=lidar_error_epoch))v=w=0;
   float left=v-w*WHEEL_BASE_M/2,right=v+w*WHEEL_BASE_M/2;
   if(autonomous)sync_launch(&launch_pending,s.vl,s.vr,&left,&right);
   s.target_l=left;s.target_r=right;
   if(left==0.0f && right==0.0f){
    left_start.direction=0;right_start.direction=0;
    board_stop();applied_l=applied_r=0;l=(PID){0};r=(PID){0};stall_l=stall_r=0;
   }else{
    float ul=pid(&l,left-s.vl,dt,WHEEL_KP,WHEEL_KI,WHEEL_KD,.65f);
    float ur=pid(&r,right-s.vr,dt,WHEEL_KP,WHEEL_KI,WHEEL_KD,.65f);
    /* Static friction compensation follows the requested speed continuously. */
    ul+=clip(left/.08f,-1,1)*MOTOR_RUN_DUTY;
    ur+=clip(right/.08f,-1,1)*MOTOR_RUN_DUTY;
    /* Release the breakaway boost independently once each wheel is moving. */
    if(autonomous){
     if(imu_ready && sample_age(imu_stamp)<40){
      float adjust=straight_yaw_duty(v,w,gyro_rate);
      ul-=adjust;ur+=adjust;
     }
     ul=maze_start_duty(&left_start,now,left,s.vl,ul,LEFT_MOTOR_TRIM);
     ur=maze_start_duty(&right_start,now,right,s.vr,ur,RIGHT_MOTOR_TRIM);
    }else if(now-nav_start<MOTOR_KICK_MS){
     if(fabsf(left)>.025f && fabsf(s.vl)<.015f)ul=copysignf(MOTOR_KICK_DUTY,left);
     if(fabsf(right)>.025f && fabsf(s.vr)<.015f)ur=copysignf(MOTOR_KICK_DUTY,right);
    }
    if(left>0 && right>0){ul=fmaxf(0,ul);ur=fmaxf(0,ur);}
    if(left<0)ul=fminf(0,ul);
    if(right<0)ur=fminf(0,ur);
    ul=clip(ul,-MOTOR_DUTY_LIMIT,MOTOR_DUTY_LIMIT);ur=clip(ur,-MOTOR_DUTY_LIMIT,MOTOR_DUTY_LIMIT);
    float slew=MOTOR_SLEW_PER_S*dt;
    applied_l=wheel_duty_step(applied_l,ul,s.vl,left,slew,autonomous);
    applied_r=wheel_duty_step(applied_r,ur,s.vr,right,slew,autonomous);
    stall_l=(fabsf(left)>.025f&&fabsf(s.vl)<.003f)?stall_l+dt:0;
    stall_r=(fabsf(right)>.025f&&fabsf(s.vr)<.003f)?stall_r+dt:0;
    if(stall_l>1.5f||stall_r>1.5f)fail(F_STALL);
    if(!autonomous&&now-nav_start>120000)fail(F_TIMING);
    uint32_t motor_key=lock();
    if(armed&&((closed_loop&&bench_until&&bench_epoch==stop_epoch)||(autonomous&&auto_mode&&auto_epoch==stop_epoch)||!stop_latch))
     board_motor(applied_l*LEFT_MOTOR_SIGN*LEFT_MOTOR_TRIM,applied_r*RIGHT_MOTOR_SIGN*RIGHT_MOTOR_TRIM);
    unlock(motor_key);
   }
  }
  if(faults)s.state=3;
  s.fault=faults;uint32_t p=lock();pose=s;if(origin_changed)pose_origin_epoch++;unlock(p);app_diag.control_cycles++;
  uint32_t elapsed=(us()-begin)/(SystemCoreClock/1000000u);if(elapsed>app_diag.control_us_max)app_diag.control_us_max=elapsed;
  period(&deadline,10,0);
 }
}
/* SSD1306 numeric font: 5 columns, 7 rows. */
static const uint8_t digits[10][5]={{62,81,73,69,62},{0,66,127,64,0},{66,97,81,73,70},{33,65,69,75,49},{24,20,18,127,16},{39,69,69,69,57},{60,74,73,73,48},{1,113,9,5,3},{54,73,73,73,54},{6,73,73,41,30}};
static bool oled_command(uint8_t *cmd,uint16_t n){return HAL_I2C_Mem_Write(&hi2c2,OLED_ADDR,0,1,cmd,n,4)==HAL_OK;}
static void oled_task(void *arg){
 (void)arg; if(!OLED_ENABLE){for(;;)osDelay(1000);} osDelay(300);uint8_t init[]={0xAE,0xD5,0x80,0xA8,63,0xD3,0,0x40,0x8D,0x14,0x20,0,0xA1,0xC8,0xDA,0x12,0x81,0x7F,0xD9,0xF1,0xDB,0x40,0xA4,0xA6,0xAF};
 if(i2c_take()){if(!oled_command(init,sizeof init))app_diag.oled_errors++;osMutexRelease(i2c_mutex);}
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
   if(i2c_take()){uint8_t pos[]={0x21,chunk*32,chunk*32+31,0x22,page,page};
    if(!oled_command(pos,sizeof pos)||HAL_I2C_Mem_Write(&hi2c2,OLED_ADDR,0x40,1,pixels+chunk*32,32,4)!=HAL_OK)app_diag.oled_errors++;
    osMutexRelease(i2c_mutex);
   }
  }page=(page+1)%8;period(&deadline,50,5);
 }
}
static void telemetry_task(void *arg){
 (void)arg;uint32_t deadline=osKernelGetTickCount();static uint16_t panorama[360];unsigned sector=0,maprow=0;uint32_t maprev=0;uint8_t drive_reason=DRIVE_OK;
 for(;;){observed(6);for(unsigned k=0;k<7;k++)if(threads[k])app_diag.stack_free_bytes[k]=osThreadGetStackSpace(threads[k]);if(!tx_busy){Pose s=snapshot();
   /* Send all ten Bluetooth sectors from one complete physical revolution. */
   if(sector==0){
    uint32_t key=lock();uint32_t stamp=radar_tick;
    memcpy(panorama,radar_revolution,sizeof panorama);unlock(key);
    if(!stamp || sample_age(stamp)>=350)memset(panorama,0,sizeof panorama);
   }
   int n=snprintf((char*)tx_buffer,sizeof tx_buffer,"P,%lu,%ld,%ld,%ld,%lu,%lu,%ld,%ld,%lu,%lu,%lu,%lu,%lu,%lu\nL,%u",
    (unsigned long)osKernelGetTickCount(),(long)(s.x*1000),(long)(s.y*1000),(long)(s.h*1000),(unsigned long)s.state,(unsigned long)s.fault,
    (long)(target_x*1000),(long)(target_y*1000),(unsigned long)app_diag.imu_samples,(unsigned long)app_diag.lidar_points,
    (unsigned long)app_diag.lidar_drop,(unsigned long)app_diag.control_late,(unsigned long)app_diag.control_us_max,(unsigned long)app_diag.imu_missed,sector*36);
   for(unsigned i=0;i<36&&n>0&&(unsigned)n<sizeof tx_buffer-12;i++)n+=snprintf((char*)tx_buffer+n,sizeof tx_buffer-n,",%u",panorama[sector*36+i]);
   if(n>0&&(unsigned)n<sizeof tx_buffer-250){
    tx_buffer[n++]='\n';
    if(osMutexAcquire(nav_mutex,0)==osOK){
     NavStatus ns=published_nav;drive_reason=ns.drive_reason;if(maprow==0)maprev=ns.revision;
     n+=snprintf((char*)tx_buffer+n,sizeof tx_buffer-n,"N,%lu,%lu,%u,%u,%lu,%lu,%ld,%lu,%lu,%lu,%lu,%lu,%lu,%u,%u\nG,%lu,%u,",
      (unsigned long)ns.state,(unsigned long)ns.revision,ns.known,ns.occupied,(unsigned long)ns.icp_ok,(unsigned long)ns.icp_rejected,(long)(ns.icp_rms*1000),
      (unsigned long)ns.exit_ms,(unsigned long)ns.return_ms,(unsigned long)armed,(unsigned long)command_code,(unsigned long)command_result,(unsigned long)scan_drops,pot_adc,key_adc,(unsigned long)maprev,maprow);
     for(unsigned i=0;i<NAV_W;i++){int8_t val=nav_map[maprow*NAV_W+i];tx_buffer[n++]=val>=8?'2':val<=-2?'1':'0';}tx_buffer[n++]='\n';maprow=(maprow+1)%NAV_W;
     /* A,x_mm,y_mm: actual local steering target, once per panorama. */
     if(auto_mode && sector==0 && ns.lookahead_valid && (unsigned)n<sizeof tx_buffer-32)
      n+=snprintf((char*)tx_buffer+n,sizeof tx_buffer-n,"A,%ld,%ld\n",
       (long)(ns.lookahead_x*1000),(long)(ns.lookahead_y*1000));
     osMutexRelease(nav_mutex);
    }
    int32_t el,er;board_encoder_snapshot(&el,&er);
    if((unsigned)n<sizeof tx_buffer-100)n+=snprintf((char*)tx_buffer+n,sizeof tx_buffer-n,"D,%ld,%ld,%ld,%ld,%ld,%lu,%lu\n",(long)el,(long)er,(long)(s.vl*1000),(long)(s.vr*1000),(long)(gyro_rate*1000),(unsigned long)imu_ready,(unsigned long)app_diag.imu_errors);
    if((unsigned)n<sizeof tx_buffer-100)n+=snprintf((char*)tx_buffer+n,sizeof tx_buffer-n,"I,%ld,%ld,%ld,%ld,%ld,%ld\n",(long)accel_mg[0],(long)accel_mg[1],(long)accel_mg[2],(long)gyro_mrad[0],(long)gyro_mrad[1],(long)gyro_mrad[2]);
    if(auto_mode && (sector%2)==0 && (unsigned)n<sizeof tx_buffer-48){
     /* Targets in mm/s, signed PWM timer counts in wheel coordinates (4500 = full duty). */
     uint32_t key=lock();
     int32_t pwm_l=((int32_t)TIM4->CCR1-(int32_t)TIM4->CCR2)*LEFT_MOTOR_SIGN;
     int32_t pwm_r=((int32_t)TIM4->CCR3-(int32_t)TIM4->CCR4)*RIGHT_MOTOR_SIGN;
     unlock(key);
     n+=snprintf((char*)tx_buffer+n,sizeof tx_buffer-n,"M,%ld,%ld,%ld,%ld\n",
       (long)(s.target_l*1000),(long)(s.target_r*1000),(long)pwm_l,(long)pwm_r);
    }
    if((sector%2)==1 && (unsigned)n<sizeof tx_buffer-64){
     n+=snprintf((char*)tx_buffer+n,sizeof tx_buffer-n,"J,2,%lu,%lu,%u\n",
       (unsigned long)imu_fault_reason,(unsigned long)imu_fault_hal,(unsigned)drive_reason);
     if((lidar_error_epoch||s.fault==F_UART)&&(unsigned)n<sizeof tx_buffer-80)
      n+=snprintf((char*)tx_buffer+n,sizeof tx_buffer-n,"U,%lu,%lu,%lu,%lu,%lu,%lu\n",
       (unsigned long)lidar_error_epoch,(unsigned long)lidar_good_epoch,(unsigned long)lidar_hal_error,
       (unsigned long)bluetooth_hal_error,(unsigned long)app_diag.rx_overflow,(unsigned long)app_diag.cmd_drop);
    }
    tx_busy=1;
    if(HAL_UART_Transmit_DMA(&huart3,tx_buffer,n)!=HAL_OK){tx_busy=0;app_diag.tx_drop++;}
   }sector=(sector+1)%10;
  }else app_diag.tx_drop++;
  period(&deadline,50,6);
 }
}
void app_init(void){
 CoreDebug->DEMCR|=CoreDebug_DEMCR_TRCENA_Msk;DWT->CYCCNT=0;DWT->CTRL|=DWT_CTRL_CYCCNTENA_Msk;
 const osMutexAttr_t ma={.name="I2C",.attr_bits=osMutexPrioInherit};
 i2c_mutex=osMutexNew(&ma);nav_mutex=osMutexNew(NULL);imu_sem=osSemaphoreNew(1,0,NULL);
 const osMessageQueueAttr_t qa={.name="Q_Lidar"},qb={.name="Q_Cmd"},qc={.name="Q_Path"};
 Q_Lidar=osMessageQueueNew(LIDAR_POOL,sizeof(Block),&qa);Q_Cmd=osMessageQueueNew(8,sizeof(Cmd),&qb);Q_Path=osMessageQueueNew(PATH_CAP,sizeof(Point),&qc);Q_Scan=osMessageQueueNew(1,sizeof(NavScan),NULL);
 if(!i2c_mutex||!nav_mutex||!imu_sem||!Q_Lidar||!Q_Cmd||!Q_Path||!Q_Scan)Error_Handler();
 const osThreadAttr_t ct={.name="Control",.stack_size=2048,.priority=osPriorityHigh},it={.name="IMU",.stack_size=1536,.priority=osPriorityHigh1},
 lt={.name="LiDAR",.stack_size=1536,.priority=osPriorityAboveNormal},rt={.name="BluetoothRX",.stack_size=1536,.priority=osPriorityAboveNormal1},
 pt={.name="Planner",.stack_size=6144,.priority=osPriorityNormal},ot={.name="OLED",.stack_size=1536,.priority=osPriorityBelowNormal},tt={.name="Telemetry",.stack_size=2048,.priority=osPriorityLow};
 threads[0]=osThreadNew(control_task,0,&ct);threads[1]=osThreadNew(imu_task,0,&it);
 threads[2]=osThreadNew(lidar_task,0,&lt);threads[3]=rx_thread=osThreadNew(rx_task,0,&rt);
 threads[4]=osThreadNew(planner_task,0,&pt);threads[5]=osThreadNew(oled_task,0,&ot);threads[6]=osThreadNew(telemetry_task,0,&tt);
 for(unsigned k=0;k<7;k++)if(!threads[k])Error_Handler();
}


