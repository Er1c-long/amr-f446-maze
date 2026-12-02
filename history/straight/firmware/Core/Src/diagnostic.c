#include "board.h"
#include "app_config.h"
#include <stdio.h>
/* PART1_MODE=5: bare-board bring-up. Never initializes PWM or motor IO. */
volatile uint32_t diag_heartbeat,diag_button_raw,diag_button_presses;
void diagnostic_run(void){
 UART_HandleTypeDef usb={0};GPIO_InitTypeDef g={0};
 __HAL_RCC_GPIOA_CLK_ENABLE();__HAL_RCC_GPIOC_CLK_ENABLE();__HAL_RCC_USART2_CLK_ENABLE();
 g.Pin=GPIO_PIN_5;g.Mode=GPIO_MODE_OUTPUT_PP;g.Pull=GPIO_NOPULL;g.Speed=GPIO_SPEED_FREQ_LOW;HAL_GPIO_Init(GPIOA,&g);
 g.Pin=GPIO_PIN_13;g.Mode=GPIO_MODE_INPUT;g.Pull=GPIO_PULLUP;HAL_GPIO_Init(GPIOC,&g);
 g.Pin=GPIO_PIN_2|GPIO_PIN_3;g.Mode=GPIO_MODE_AF_PP;g.Pull=GPIO_PULLUP;g.Alternate=GPIO_AF7_USART2;HAL_GPIO_Init(GPIOA,&g);
 usb.Instance=USART2;usb.Init.BaudRate=115200;usb.Init.WordLength=UART_WORDLENGTH_8B;usb.Init.StopBits=UART_STOPBITS_1;usb.Init.Parity=UART_PARITY_NONE;usb.Init.Mode=UART_MODE_TX_RX;usb.Init.HwFlowCtl=UART_HWCONTROL_NONE;usb.Init.OverSampling=UART_OVERSAMPLING_16;
 if(HAL_UART_Init(&usb)!=HAL_OK)Error_Handler();
 unsigned previous=1;uint32_t report=0;
 for(;;){
  unsigned b=HAL_GPIO_ReadPin(GPIOC,GPIO_PIN_13)==GPIO_PIN_SET;diag_button_raw=b;
  if(!b&&previous)diag_button_presses++;previous=b;
  if(!b)HAL_GPIO_WritePin(GPIOA,GPIO_PIN_5,GPIO_PIN_SET);
  else HAL_GPIO_WritePin(GPIOA,GPIO_PIN_5,(HAL_GetTick()/500)%2?GPIO_PIN_SET:GPIO_PIN_RESET);
  if(HAL_GetTick()-report>=500){report=HAL_GetTick();diag_heartbeat++;
   char line[128];int n=snprintf(line,sizeof line,"BOARD,F446RE,%lu,B1=%lu,PRESS=%lu,MOTOR=DISABLED,CLOCK=%lu\r\n",(unsigned long)diag_heartbeat,(unsigned long)diag_button_raw,(unsigned long)diag_button_presses,(unsigned long)SystemCoreClock);
   HAL_UART_Transmit(&usb,(uint8_t*)line,(uint16_t)n,30);
  }
  HAL_Delay(20);
 }
}
