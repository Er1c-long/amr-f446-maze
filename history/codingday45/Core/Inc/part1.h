#pragma once
#include <stdint.h>
#include "cmsis_os2.h"
void part1_timer_isr(void);
typedef struct {uint32_t tick,event,sample,waiting;} Part1Event;
extern volatile uint32_t part1_produced,part1_consumed,part1_rejected,part1_sem_events,part1_mutex_low,part1_mutex_high,part1_task_a,part1_task_b;
extern Part1Event part1_trace[64];
extern volatile uint32_t part1_trace_count;

void p1_periodic_a(void *arg);
void p1_periodic_b(void *arg);
void p1_producer(void *arg);
void p1_consumer(void *arg);
void p1_semaphore_task(void *arg);
void p1_low(void *arg);
void p1_medium(void *arg);
void p1_high(void *arg);
extern osMessageQueueId_t p1_queue;
extern osSemaphoreId_t p1_sem;
extern osMutexId_t p1_mutex;
