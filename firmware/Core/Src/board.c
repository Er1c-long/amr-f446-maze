#include "board.h"
#include "app.h"
#include "part1.h"
#include "app_config.h"
#include <math.h>
UART_HandleTypeDef huart1,huart3;
I2C_HandleTypeDef hi2c2;
TIM_HandleTypeDef htim3,htim4,htim7;
static ADC_HandleTypeDef adc;
static DMA_HandleTypeDef lidar_dma,bt_dma;
static volatile uint32_t enc_l,enc_r;
/* In continuous quadrature rotation B alternates at successive A transitions. */
static uint32_t previous_left_b;
static volatile unsigned left_equal_samples;
bool board_left_phase_stuck(void){return left_equal_samples>=4;}
static void ck(HAL_StatusTypeDef s){if(s!=HAL_OK)Error_Handler();}
static void gpio(GPIO_TypeDef *p,uint32_t pins,uint32_t mode,uint32_t pull,uint32_t af){
 GPIO_InitTypeDef g={0};g.Pin=pins;g.Mode=mode;g.Pull=pull;g.Speed=GPIO_SPEED_FREQ_VERY_HIGH;g.Alternate=af;HAL_GPIO_Init(p,&g);
}
static void irq(IRQn_Type n){HAL_NVIC_SetPriority(n,6,0);HAL_NVIC_EnableIRQ(n);}
static void uart(UART_HandleTypeDef *u,USART_TypeDef *instance,uint32_t baud){
 u->Instance=instance;u->Init.BaudRate=baud;u->Init.WordLength=UART_WORDLENGTH_8B;u->Init.StopBits=UART_STOPBITS_1;u->Init.Parity=UART_PARITY_NONE;u->Init.Mode=UART_MODE_TX_RX;u->Init.HwFlowCtl=UART_HWCONTROL_NONE;u->Init.OverSampling=UART_OVERSAMPLING_16;ck(HAL_UART_Init(u));
}
void board_init(void){
 __HAL_RCC_GPIOA_CLK_ENABLE();__HAL_RCC_GPIOB_CLK_ENABLE();__HAL_RCC_GPIOC_CLK_ENABLE();
 __HAL_RCC_TIM3_CLK_ENABLE();__HAL_RCC_TIM4_CLK_ENABLE();__HAL_RCC_TIM7_CLK_ENABLE();
 __HAL_RCC_USART1_CLK_ENABLE();__HAL_RCC_USART3_CLK_ENABLE();__HAL_RCC_I2C2_CLK_ENABLE();
 __HAL_RCC_DMA1_CLK_ENABLE();__HAL_RCC_DMA2_CLK_ENABLE();__HAL_RCC_ADC1_CLK_ENABLE();
 gpio(GPIOB,GPIO_PIN_6|GPIO_PIN_7|GPIO_PIN_8|GPIO_PIN_9,GPIO_MODE_AF_PP,GPIO_NOPULL,GPIO_AF2_TIM4);
 gpio(GPIOA,GPIO_PIN_6|GPIO_PIN_7,GPIO_MODE_AF_PP,GPIO_PULLUP,GPIO_AF2_TIM3);
 gpio(GPIOC,GPIO_PIN_6|GPIO_PIN_7,GPIO_MODE_INPUT,GPIO_PULLUP,0);
 gpio(GPIOC,GPIO_PIN_13,GPIO_MODE_INPUT,GPIO_PULLUP,0);
 gpio(GPIOA,GPIO_PIN_0|GPIO_PIN_1,GPIO_MODE_ANALOG,GPIO_NOPULL,0);
 gpio(GPIOA,GPIO_PIN_9|GPIO_PIN_10,GPIO_MODE_AF_PP,GPIO_PULLUP,GPIO_AF7_USART1);
 gpio(GPIOC,GPIO_PIN_10|GPIO_PIN_11,GPIO_MODE_AF_PP,GPIO_PULLUP,GPIO_AF7_USART3);
 gpio(GPIOB,GPIO_PIN_10,GPIO_MODE_AF_OD,GPIO_PULLUP,GPIO_AF4_I2C2);
 gpio(GPIOC,GPIO_PIN_12,GPIO_MODE_AF_OD,GPIO_PULLUP,GPIO_AF4_I2C2);
 htim4.Instance=TIM4;htim4.Init.Prescaler=0;htim4.Init.Period=4499;htim4.Init.CounterMode=TIM_COUNTERMODE_UP;ck(HAL_TIM_PWM_Init(&htim4));
 TIM_OC_InitTypeDef oc={0};oc.OCMode=TIM_OCMODE_PWM1;oc.OCPolarity=TIM_OCPOLARITY_HIGH;
 uint32_t ch[]={TIM_CHANNEL_1,TIM_CHANNEL_2,TIM_CHANNEL_3,TIM_CHANNEL_4};
 for(unsigned i=0;i<4;i++){ck(HAL_TIM_PWM_ConfigChannel(&htim4,&oc,ch[i]));ck(HAL_TIM_PWM_Start(&htim4,ch[i]));}
 board_stop();
 htim3.Instance=TIM3;htim3.Init.Prescaler=89;htim3.Init.ClockDivision=TIM_CLOCKDIVISION_DIV4;htim3.Init.Period=65535;htim3.Init.CounterMode=TIM_COUNTERMODE_UP;ck(HAL_TIM_IC_Init(&htim3));
 TIM_IC_InitTypeDef ic={0};ic.ICPolarity=TIM_INPUTCHANNELPOLARITY_RISING;ic.ICSelection=TIM_ICSELECTION_DIRECTTI;ic.ICPrescaler=TIM_ICPSC_DIV1;ic.ICFilter=15;
 ck(HAL_TIM_IC_ConfigChannel(&htim3,&ic,TIM_CHANNEL_1));ic.ICPolarity=TIM_INPUTCHANNELPOLARITY_BOTHEDGE;ck(HAL_TIM_IC_ConfigChannel(&htim3,&ic,TIM_CHANNEL_2));irq(TIM3_IRQn);
 htim7.Instance=TIM7;htim7.Init.Prescaler=8999;htim7.Init.Period=99;htim7.Init.CounterMode=TIM_COUNTERMODE_UP;ck(HAL_TIM_Base_Init(&htim7));irq(TIM7_IRQn);
 hi2c2.Instance=I2C2;hi2c2.Init.ClockSpeed=400000;hi2c2.Init.DutyCycle=I2C_DUTYCYCLE_2;hi2c2.Init.AddressingMode=I2C_ADDRESSINGMODE_7BIT;ck(HAL_I2C_Init(&hi2c2));
 irq(I2C2_EV_IRQn);irq(I2C2_ER_IRQn);
 uart(&huart1,USART1,460800);uart(&huart3,USART3,115200);
 lidar_dma.Instance=DMA2_Stream2;lidar_dma.Init.Channel=DMA_CHANNEL_4;lidar_dma.Init.Direction=DMA_PERIPH_TO_MEMORY;lidar_dma.Init.MemInc=DMA_MINC_ENABLE;lidar_dma.Init.PeriphDataAlignment=DMA_PDATAALIGN_BYTE;lidar_dma.Init.MemDataAlignment=DMA_MDATAALIGN_BYTE;lidar_dma.Init.Mode=DMA_CIRCULAR;lidar_dma.Init.Priority=DMA_PRIORITY_HIGH;ck(HAL_DMA_Init(&lidar_dma));__HAL_LINKDMA(&huart1,hdmarx,lidar_dma);
 bt_dma.Instance=DMA1_Stream3;bt_dma.Init.Channel=DMA_CHANNEL_4;bt_dma.Init.Direction=DMA_MEMORY_TO_PERIPH;bt_dma.Init.MemInc=DMA_MINC_ENABLE;bt_dma.Init.PeriphDataAlignment=DMA_PDATAALIGN_BYTE;bt_dma.Init.MemDataAlignment=DMA_MDATAALIGN_BYTE;bt_dma.Init.Mode=DMA_NORMAL;bt_dma.Init.Priority=DMA_PRIORITY_LOW;ck(HAL_DMA_Init(&bt_dma));__HAL_LINKDMA(&huart3,hdmatx,bt_dma);
 irq(DMA2_Stream2_IRQn);irq(DMA1_Stream3_IRQn);irq(USART1_IRQn);irq(USART3_IRQn);
 adc.Instance=ADC1;adc.Init.ClockPrescaler=ADC_CLOCK_SYNC_PCLK_DIV4;adc.Init.Resolution=ADC_RESOLUTION_12B;adc.Init.DataAlign=ADC_DATAALIGN_RIGHT;adc.Init.NbrOfConversion=1;adc.Init.EOCSelection=ADC_EOC_SINGLE_CONV;ck(HAL_ADC_Init(&adc));
 ADC_ChannelConfTypeDef ac={0};ac.Channel=ADC_CHANNEL_0;ac.Rank=1;ac.SamplingTime=ADC_SAMPLETIME_144CYCLES;ck(HAL_ADC_ConfigChannel(&adc,&ac));
}
void board_start_io(void){ck(HAL_TIM_IC_Start_IT(&htim3,TIM_CHANNEL_1));ck(HAL_TIM_IC_Start_IT(&htim3,TIM_CHANNEL_2));ck(HAL_TIM_Base_Start_IT(&htim7));}
void board_stop(void){if(htim4.Instance){TIM4->CCR1=0;TIM4->CCR2=0;TIM4->CCR3=0;TIM4->CCR4=0;}}
void board_motor(float l,float r){
 if(!MOTOR_ENABLE || board_estop() || !isfinite(l)||!isfinite(r)){board_stop();return;}
 l=fmaxf(-MOTOR_DUTY_LIMIT,fminf(MOTOR_DUTY_LIMIT,l));r=fmaxf(-MOTOR_DUTY_LIMIT,fminf(MOTOR_DUTY_LIMIT,r));
 /* Clear inactive bridge input before applying PWM, including direction changes. */
 if(l>=0){TIM4->CCR2=0;TIM4->CCR1=(uint32_t)(l*4500);}else{TIM4->CCR1=0;TIM4->CCR2=(uint32_t)(-l*4500);}
 if(r>=0){TIM4->CCR4=0;TIM4->CCR3=(uint32_t)(r*4500);}else{TIM4->CCR3=0;TIM4->CCR4=(uint32_t)(-r*4500);}
}
void board_encoder_snapshot(int32_t *l,int32_t *r){uint32_t p=__get_PRIMASK();__disable_irq();*l=(int32_t)enc_l;*r=(int32_t)enc_r;__set_PRIMASK(p);}
/* Only Control accesses ADC, so channel selection cannot race another task. */
static uint16_t analog(uint32_t channel){ADC_ChannelConfTypeDef ac={0};ac.Channel=channel;ac.Rank=1;ac.SamplingTime=ADC_SAMPLETIME_144CYCLES;if(HAL_ADC_ConfigChannel(&adc,&ac)!=HAL_OK)return 4095;if(HAL_ADC_Start(&adc)!=HAL_OK)return 4095;if(HAL_ADC_PollForConversion(&adc,1)!=HAL_OK){HAL_ADC_Stop(&adc);return 4095;}uint16_t v=(uint16_t)HAL_ADC_GetValue(&adc);HAL_ADC_Stop(&adc);return v;}
uint16_t board_pot(void){return POT_ENABLE?analog(ADC_CHANNEL_0):1365;}
uint16_t board_keys_adc(void){return ADC_KEYS_ENABLE?analog(ADC_CHANNEL_1):4095;}
bool board_estop(void){return HAL_GPIO_ReadPin(GPIOC,GPIO_PIN_13)==ESTOP_ACTIVE_LEVEL;}
void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *t){
 if(t->Instance!=TIM3)return;
 const uint32_t phases=GPIOC->IDR;
 if(t->Channel==HAL_TIM_ACTIVE_CHANNEL_2){
  uint32_t b=phases&GPIO_PIN_7;
  if(b!=previous_left_b)left_equal_samples=0;
  else if(left_equal_samples<4)left_equal_samples++;
  previous_left_b=b;
  if(!(GPIOA->IDR&GPIO_PIN_7))return;
  enc_l+=b?1u:UINT32_MAX;
 }
 if(t->Channel==HAL_TIM_ACTIVE_CHANNEL_1){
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
void I2C2_EV_IRQHandler(void){HAL_I2C_EV_IRQHandler(&hi2c2);}
void I2C2_ER_IRQHandler(void){HAL_I2C_ER_IRQHandler(&hi2c2);}
