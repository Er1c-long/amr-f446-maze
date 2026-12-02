#ifndef APP_H
#define APP_H
#include <stdint.h>
#include "cmsis_os2.h"
#include <stdbool.h>
#define PATH_CAP 64u
#define F_IMU 1u
#define F_UART 2u
#define F_TIMING 4u
#define F_STALL 8u
#define F_LIDAR 16u
#define F_ESTOP 32u
#define F_OBSTACLE 64u
typedef struct { uint32_t kind,epoch; float x,y; } Cmd;
typedef struct { float x,y; uint32_t last; float end_x,end_y,axis; } Point;
typedef struct { uint32_t slot,half,sequence; } Block;

extern bool imu_configured;
extern osThreadId_t threads[7],rx_thread;
extern osMutexId_t i2c_mutex,nav_mutex;
extern osSemaphoreId_t imu_sem;
extern osMessageQueueId_t Q_Lidar,Q_Cmd,Q_Path;
extern uint8_t rx_byte;
void fail(uint32_t fault);
bool regwrite(uint8_t reg,uint8_t value);
bool board_recover_imu(void);
bool oled_command(uint8_t *cmd,uint16_t length);
bool lidar_restart(void);
extern uint8_t dma_rx[];
void reset_lidar_pool(void);
void control_task(void *arg);
void imu_task(void *arg);
void lidar_task(void *arg);
void rx_task(void *arg);
void planner_task(void *arg);
void oled_task(void *arg);
void telemetry_task(void *arg);
uint32_t app_logic_selftest(void);
void app_timer_isr(void);
typedef struct {
 volatile uint32_t imu_samples,imu_missed,imu_errors,lidar_blocks,lidar_drop,lidar_points;
 volatile uint32_t uart_errors,rx_overflow,cmd_drop,tx_drop,control_cycles,control_late;
 volatile uint32_t control_us_max,lidar_us_max,imu_us_max,i2c_wait_us_max;
 volatile uint32_t task_runs[7],task_gap_ms_max[7],task_late[7],stack_free_bytes[7];
 volatile uint32_t oled_errors,invalid_commands,path_overflow;
 volatile uint32_t imu_locks,oled_locks,cmd_taken,path_sent,path_taken;
} AppDiagnostics;
extern AppDiagnostics app_diag;
#endif
