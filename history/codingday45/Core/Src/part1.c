#include "board.h"
#include "app_config.h"
#include "part1.h"
#include "cmsis_os2.h"
volatile uint32_t part1_produced,part1_consumed,part1_rejected,part1_sem_events,part1_mutex_low,part1_mutex_high,part1_task_a,part1_task_b;
Part1Event part1_trace[64];volatile uint32_t part1_trace_count;
osMessageQueueId_t p1_queue;
osSemaphoreId_t p1_sem;
osMutexId_t p1_mutex;
static uint32_t epoch;
static void trace(uint32_t event,uint32_t value){uint32_t key=__get_PRIMASK();__disable_irq();uint32_t i=part1_trace_count;if(i<64){part1_trace[i]=(Part1Event){osKernelGetTickCount()-epoch,event,value,p1_queue?osMessageQueueGetCount(p1_queue):0};part1_trace_count=i+1;}__set_PRIMASK(key);}
static void every(uint32_t *tick,uint32_t ms){*tick+=ms;if((int32_t)(*tick-osKernelGetTickCount())>0)osDelayUntil(*tick);else *tick=osKernelGetTickCount();}
void p1_periodic_a(void *arg){(void)arg;uint32_t t=osKernelGetTickCount();for(;;){part1_task_a++;trace(1,part1_task_a);every(&t,10);}}
void p1_periodic_b(void *arg){(void)arg;uint32_t t=osKernelGetTickCount();for(;;){part1_task_b++;trace(2,part1_task_b);every(&t,50);}}
void p1_producer(void *arg){(void)arg;uint32_t t=osKernelGetTickCount();epoch=t;for(;;){uint32_t value=++part1_produced;if(osMessageQueuePut(p1_queue,&value,0,0)==osOK)trace(3,value);else{part1_rejected++;trace(4,value);}every(&t,20);}}
void p1_consumer(void *arg){(void)arg;for(;;){uint32_t value;osMessageQueueGet(p1_queue,&value,0,osWaitForever);part1_consumed++;trace(5,value);/* Delay models exactly47ms service latency; it is not CPU execution-time measurement. */osDelay(47);}}
void p1_semaphore_task(void *arg){(void)arg;for(;;){osSemaphoreAcquire(p1_sem,osWaitForever);part1_sem_events++;trace(6,part1_sem_events);}}
void part1_timer_isr(void){if(p1_sem)osSemaphoreRelease(p1_sem);}
void p1_low(void *arg){(void)arg;for(;;){osMutexAcquire(p1_mutex,osWaitForever);part1_mutex_low++;trace(7,osThreadGetPriority(osThreadGetId()));/* Busy work retains CPU need so priority inheritance is observable. */uint32_t until=osKernelGetTickCount()+30;while((int32_t)(osKernelGetTickCount()-until)<0){}trace(8,osThreadGetPriority(osThreadGetId()));osMutexRelease(p1_mutex);osDelay(30);}}
void p1_medium(void *arg){(void)arg;osDelay(10);for(;;){uint32_t until=osKernelGetTickCount()+20;while((int32_t)(osKernelGetTickCount()-until)<0){}osDelay(40);}}
void p1_high(void *arg){(void)arg;osDelay(5);for(;;){uint32_t t=osKernelGetTickCount();osMutexAcquire(p1_mutex,osWaitForever);part1_mutex_high++;trace(9,osKernelGetTickCount()-t);osMutexRelease(p1_mutex);osDelay(60);}}
