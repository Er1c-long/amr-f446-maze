#pragma once
#include "main.h"
#include <stdbool.h>
extern UART_HandleTypeDef huart1,huart3;
extern I2C_HandleTypeDef hi2c2;
extern TIM_HandleTypeDef htim3,htim4,htim7;
extern ADC_HandleTypeDef adc;
extern DMA_HandleTypeDef lidar_dma,bt_dma;
void board_start_io(void);
void board_motor(float left,float right);
void board_stop(void);
void board_encoder_snapshot(int32_t *left,int32_t *right);
bool board_left_phase_stuck(void);
void board_encoder_diagnostics(int32_t *left,int32_t *right,uint32_t *left_edges,uint32_t *right_edges);
uint16_t board_pot(void);
bool board_estop(void);
