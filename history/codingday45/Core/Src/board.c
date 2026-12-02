#include "board.h"
#include "app.h"
#include "part1.h"
#include "app_config.h"
#include <math.h>
UART_HandleTypeDef huart1,huart3;
I2C_HandleTypeDef hi2c2;
TIM_HandleTypeDef htim3,htim4,htim7;
ADC_HandleTypeDef adc;
DMA_HandleTypeDef lidar_dma,bt_dma;
static volatile uint32_t enc_l,enc_r;
static volatile uint32_t left_edges,right_edges;
/* In continuous quadrature rotation B alternates at successive A transitions. */
static uint32_t previous_left_b;
static volatile unsigned left_equal_samples;
bool board_left_phase_stuck(void){return left_equal_samples>=4;}
void board_stop(void){if(htim4.Instance){TIM4->CCR1=0;TIM4->CCR2=0;TIM4->CCR3=0;TIM4->CCR4=0;}}
void board_motor(float l,float r){
 if(!MOTOR_ENABLE || board_estop() || !isfinite(l)||!isfinite(r)){board_stop();return;}
 l=fmaxf(-MOTOR_DUTY_LIMIT,fminf(MOTOR_DUTY_LIMIT,l));r=fmaxf(-MOTOR_DUTY_LIMIT,fminf(MOTOR_DUTY_LIMIT,r));
 /* Clear inactive bridge input before applying PWM, including direction changes. */
 /* Car 031: PB9 alone drove the physical right wheel backward. */
 if(l>=0){TIM4->CCR2=0;TIM4->CCR1=(uint32_t)(l*4500);}else{TIM4->CCR1=0;TIM4->CCR2=(uint32_t)(-l*4500);}
 if(r>=0){TIM4->CCR4=0;TIM4->CCR3=(uint32_t)(r*4500);}else{TIM4->CCR3=0;TIM4->CCR4=(uint32_t)(-r*4500);}
}
void board_encoder_snapshot(int32_t *l,int32_t *r){uint32_t p=__get_PRIMASK();__disable_irq();*l=(int32_t)enc_l;*r=(int32_t)enc_r;__set_PRIMASK(p);}
uint16_t board_pot(void){if(HAL_ADC_Start(&adc)!=HAL_OK)return 0;if(HAL_ADC_PollForConversion(&adc,1)!=HAL_OK)return 0;return (uint16_t)HAL_ADC_GetValue(&adc);}
bool board_estop(void){return HAL_GPIO_ReadPin(GPIOC,GPIO_PIN_13)==ESTOP_ACTIVE_LEVEL;}
void board_encoder_diagnostics(int32_t *l,int32_t *r,uint32_t *le,uint32_t *re){
 uint32_t mask=__get_PRIMASK();
 __disable_irq();
 *l=(int32_t)enc_l; *r=(int32_t)enc_r;
 *le=left_edges; *re=right_edges;
 __set_PRIMASK(mask);
}
void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *t){
 if(t->Instance!=TIM3)return;
 const uint32_t phases=GPIOC->IDR;
 if(t->Channel==HAL_TIM_ACTIVE_CHANNEL_2){
  uint32_t b=phases&GPIO_PIN_7;
  if(b!=previous_left_b)left_equal_samples=0;
  else if(left_equal_samples<4)left_equal_samples++;
  previous_left_b=b;
  if(!(GPIOA->IDR&GPIO_PIN_7))return;
  left_edges++;
  enc_l+=b?1u:UINT32_MAX;
 }
 if(t->Channel==HAL_TIM_ACTIVE_CHANNEL_1){
  right_edges++;
  enc_r+=(phases&GPIO_PIN_6)?1u:UINT32_MAX;
 }
}
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *t){if(t->Instance==TIM6)HAL_IncTick();if(t->Instance==TIM7){
#if PART1_MODE
part1_timer_isr();
#else
app_timer_isr();
#endif
}}
void TIM3_IRQHandler(void){HAL_TIM_IRQHandler(&htim3);}
void TIM7_IRQHandler(void){HAL_TIM_IRQHandler(&htim7);}
void DMA2_Stream2_IRQHandler(void){HAL_DMA_IRQHandler(&lidar_dma);}
void DMA1_Stream3_IRQHandler(void){HAL_DMA_IRQHandler(&bt_dma);}
void USART1_IRQHandler(void){HAL_UART_IRQHandler(&huart1);}
void USART3_IRQHandler(void){HAL_UART_IRQHandler(&huart3);}
