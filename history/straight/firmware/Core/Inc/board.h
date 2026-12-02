#pragma once
#include "main.h"
#include <stdbool.h>
extern UART_HandleTypeDef huart1,huart3;
extern I2C_HandleTypeDef hi2c2;
extern TIM_HandleTypeDef htim3,htim4,htim7;
void board_init(void);
void board_start_io(void);
void board_motor(float left,float right);
void board_stop(void);
void board_encoder_snapshot(int32_t *left,int32_t *right);
uint16_t board_pot(void);
bool board_estop(void);
bool board_left_phase_stuck(void);
uint16_t board_keys_adc(void);
