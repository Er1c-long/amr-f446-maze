#include "board.h"
#include "app_config.h"
#include "part1.h"
#include "cmsis_os2.h"
volatile uint32_t part1_produced,part1_consumed,part1_rejected,part1_sem_events,part1_mutex_low,part1_mutex_high,part1_task_a,part1_task_b;
Part1Event part1_trace[64];volatile uint32_t part1_trace_count;
static osMessageQueueId_t queue;
static osSemaphoreId_t sem;
static osMutexId_t mutex;
static uint32_t epoch;
static void trace(uint32_t event,uint32_t value){uint32_t key=__get_PRIMASK();__disable_irq();uint32_t i=part1_trace_count;if(i<64){part1_trace[i]=(Part1Event){osKernelGetTickCount()-epoch,event,value,queue?osMessageQueueGetCount(queue):0};part1_trace_count=i+1;}__set_PRIMASK(key);}
static void every(uint32_t *tick,uint32_t ms){*tick+=ms;if((int32_t)(*tick-osKernelGetTickCount())>0)osDelayUntil(*tick);else *tick=osKernelGetTickCount();}
static void periodic_a(void *arg){(void)arg;uint32_t t=osKernelGetTickCount();for(;;){part1_task_a++;trace(1,part1_task_a);every(&t,10);}}
static void periodic_b(void *arg){(void)arg;uint32_t t=osKernelGetTickCount();for(;;){part1_task_b++;trace(2,part1_task_b);every(&t,50);}}
static void producer(void *arg){(void)arg;uint32_t t=osKernelGetTickCount();epoch=t;for(;;){uint32_t value=++part1_produced;if(osMessageQueuePut(queue,&value,0,0)==osOK)trace(3,value);else{part1_rejected++;trace(4,value);}every(&t,20);}}
static void consumer(void *arg){(void)arg;for(;;){uint32_t value;osMessageQueueGet(queue,&value,0,osWaitForever);part1_consumed++;trace(5,value);/* Delay models exactly47ms service latency; it is not CPU execution-time measurement. */osDelay(47);}}
static void semaphore_task(void *arg){(void)arg;board_start_io();for(;;){osSemaphoreAcquire(sem,osWaitForever);part1_sem_events++;trace(6,part1_sem_events);}}
void part1_timer_isr(void){if(sem)osSemaphoreRelease(sem);}
static void low(void *arg){(void)arg;for(;;){osMutexAcquire(mutex,osWaitForever);part1_mutex_low++;trace(7,osThreadGetPriority(osThreadGetId()));/* Busy work retains CPU need so priority inheritance is observable. */uint32_t until=osKernelGetTickCount()+30;while((int32_t)(osKernelGetTickCount()-until)<0){}trace(8,osThreadGetPriority(osThreadGetId()));osMutexRelease(mutex);osDelay(30);}}
static void medium(void *arg){(void)arg;osDelay(10);for(;;){uint32_t until=osKernelGetTickCount()+20;while((int32_t)(osKernelGetTickCount()-until)<0){}osDelay(40);}}
static void high(void *arg){(void)arg;osDelay(5);for(;;){uint32_t t=osKernelGetTickCount();osMutexAcquire(mutex,osWaitForever);part1_mutex_high++;trace(9,osKernelGetTickCount()-t);osMutexRelease(mutex);osDelay(60);}}
static void spawn(osThreadFunc_t fn,const char *name,osPriority_t priority){osThreadAttr_t a={.name=name,.stack_size=1024,.priority=priority};if(!osThreadNew(fn,0,&a))Error_Handler();}
void part1_init(void){board_stop();epoch=0;
#if PART1_MODE == 1
 spawn(periodic_a,"10ms",osPriorityAboveNormal);spawn(periodic_b,"50ms",osPriorityNormal);
#elif PART1_MODE == 2
 queue=osMessageQueueNew(3,sizeof(uint32_t),0);if(!queue)Error_Handler();spawn(producer,"Producer20",osPriorityAboveNormal);spawn(consumer,"Consumer47",osPriorityNormal);
#elif PART1_MODE == 3
 sem=osSemaphoreNew(1,0,0);if(!sem)Error_Handler();spawn(semaphore_task,"IMU_sem_demo",osPriorityAboveNormal);
#elif PART1_MODE == 4
 const osMutexAttr_t a={.name="Inheritance",.attr_bits=osMutexPrioInherit};mutex=osMutexNew(&a);if(!mutex)Error_Handler();spawn(low,"Low",osPriorityLow);spawn(medium,"Medium",osPriorityNormal);spawn(high,"High",osPriorityHigh);
#endif
}
