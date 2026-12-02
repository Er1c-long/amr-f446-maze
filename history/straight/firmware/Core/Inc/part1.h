#pragma once
#include <stdint.h>
void part1_init(void);
void part1_timer_isr(void);
typedef struct {uint32_t tick,event,sample,waiting;} Part1Event;
extern volatile uint32_t part1_produced,part1_consumed,part1_rejected,part1_sem_events,part1_mutex_low,part1_mutex_high,part1_task_a,part1_task_b;
extern Part1Event part1_trace[64];
extern volatile uint32_t part1_trace_count;
