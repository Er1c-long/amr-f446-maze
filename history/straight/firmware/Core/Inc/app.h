#ifndef APP_H
#define APP_H
#include <stdint.h>
void app_init(void);
uint32_t app_logic_selftest(void);
void app_timer_isr(void);
typedef struct {
 volatile uint32_t imu_samples,imu_missed,imu_errors,lidar_blocks,lidar_drop,lidar_points;
 volatile uint32_t uart_errors,rx_overflow,cmd_drop,tx_drop,control_cycles,control_late;
 volatile uint32_t control_us_max,lidar_us_max,imu_us_max,i2c_wait_us_max;
 volatile uint32_t task_runs[7],task_gap_ms_max[7],task_late[7],stack_free_bytes[7];
 volatile uint32_t oled_errors,invalid_commands,path_overflow;
} AppDiagnostics;
extern AppDiagnostics app_diag;
#endif
