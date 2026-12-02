#include <string.h>
#include "board.h"
#include "app.h"
#include "app_config.h"
#include "part1.h"
#include "cmsis_os2.h"
void SystemClock_Config(void);

static void init_clocks_and_pins(void);
static void init_motor_pwm(void);
static void init_encoders(void);
static void init_sample_timer(void);
static void init_i2c(void);
static void init_serial_and_dma(void);
static void init_potentiometer(void);
static void startup_task(void *arg);
#if !PART1_MODE
static void create_sync_objects(void);
#endif

int main(void){
    HAL_Init();
    SystemClock_Config();
    init_clocks_and_pins();
    init_motor_pwm();
    init_encoders();
    init_sample_timer();
    init_i2c();
    init_serial_and_dma();
    init_potentiometer();
    if(osKernelInitialize()!=osOK)Error_Handler();
#if !PART1_MODE
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    create_sync_objects();
#endif
    const osThreadAttr_t boot={.name="Startup",.priority=osPriorityRealtime,.stack_size=2048};
    if(!osThreadNew(startup_task,NULL,&boot))Error_Handler();
    osKernelStart();
    Error_Handler();
}
static void ck(HAL_StatusTypeDef s){if(s!=HAL_OK)Error_Handler();}
static void gpio(GPIO_TypeDef *p,uint32_t pins,uint32_t mode,uint32_t pull,uint32_t af){
 GPIO_InitTypeDef g={0};g.Pin=pins;g.Mode=mode;g.Pull=pull;g.Speed=GPIO_SPEED_FREQ_VERY_HIGH;g.Alternate=af;HAL_GPIO_Init(p,&g);
}
static void irq(IRQn_Type n){HAL_NVIC_SetPriority(n,6,0);HAL_NVIC_EnableIRQ(n);}
static void release_i2c_lines(void){
 /* Release both open-drain lines before switching them to GPIO. */
 HAL_GPIO_WritePin(GPIOB,GPIO_PIN_10,GPIO_PIN_SET);
 HAL_GPIO_WritePin(GPIOC,GPIO_PIN_12,GPIO_PIN_SET);
 gpio(GPIOB,GPIO_PIN_10,GPIO_MODE_OUTPUT_OD,GPIO_PULLUP,0);
 gpio(GPIOC,GPIO_PIN_12,GPIO_MODE_OUTPUT_OD,GPIO_PULLUP,0);
 HAL_Delay(1);
 if(HAL_GPIO_ReadPin(GPIOC,GPIO_PIN_12)==GPIO_PIN_SET)return;
 for(unsigned pulse=0;pulse<9;pulse++){
  if(HAL_GPIO_ReadPin(GPIOB,GPIO_PIN_10)==GPIO_PIN_RESET)return;
  HAL_GPIO_WritePin(GPIOB,GPIO_PIN_10,GPIO_PIN_RESET);
  HAL_Delay(1);
  HAL_GPIO_WritePin(GPIOB,GPIO_PIN_10,GPIO_PIN_SET);
  HAL_Delay(1);
  if(HAL_GPIO_ReadPin(GPIOC,GPIO_PIN_12)==GPIO_PIN_SET)break;
 }
 if(HAL_GPIO_ReadPin(GPIOB,GPIO_PIN_10)==GPIO_PIN_RESET)return;
 HAL_GPIO_WritePin(GPIOB,GPIO_PIN_10,GPIO_PIN_RESET);
 HAL_GPIO_WritePin(GPIOC,GPIO_PIN_12,GPIO_PIN_RESET);
 HAL_Delay(1);
 HAL_GPIO_WritePin(GPIOB,GPIO_PIN_10,GPIO_PIN_SET);
 HAL_Delay(1);
 HAL_GPIO_WritePin(GPIOC,GPIO_PIN_12,GPIO_PIN_SET);
 HAL_Delay(1);
}
static void uart(UART_HandleTypeDef *u,USART_TypeDef *instance,uint32_t baud){
 u->Instance=instance;u->Init.BaudRate=baud;u->Init.WordLength=UART_WORDLENGTH_8B;u->Init.StopBits=UART_STOPBITS_1;u->Init.Parity=UART_PARITY_NONE;u->Init.Mode=UART_MODE_TX_RX;u->Init.HwFlowCtl=UART_HWCONTROL_NONE;u->Init.OverSampling=UART_OVERSAMPLING_16;
 ck(HAL_UART_Init(u));
}
static void init_clocks_and_pins(void){
 __HAL_RCC_GPIOA_CLK_ENABLE();
 __HAL_RCC_GPIOB_CLK_ENABLE();
 __HAL_RCC_GPIOC_CLK_ENABLE();
 __HAL_RCC_TIM3_CLK_ENABLE();
 __HAL_RCC_TIM4_CLK_ENABLE();
 __HAL_RCC_TIM7_CLK_ENABLE();
 __HAL_RCC_USART1_CLK_ENABLE();
 __HAL_RCC_USART3_CLK_ENABLE();
 __HAL_RCC_I2C2_CLK_ENABLE();
 __HAL_RCC_DMA1_CLK_ENABLE();
 __HAL_RCC_DMA2_CLK_ENABLE();
 __HAL_RCC_ADC1_CLK_ENABLE();
 gpio(GPIOB,GPIO_PIN_6|GPIO_PIN_7|GPIO_PIN_8|GPIO_PIN_9,GPIO_MODE_AF_PP,GPIO_NOPULL,GPIO_AF2_TIM4);
 gpio(GPIOA,GPIO_PIN_6|GPIO_PIN_7,GPIO_MODE_AF_PP,GPIO_PULLUP,GPIO_AF2_TIM3);
 gpio(GPIOC,GPIO_PIN_6|GPIO_PIN_7,GPIO_MODE_INPUT,GPIO_PULLUP,0);
 gpio(GPIOC,GPIO_PIN_13,GPIO_MODE_INPUT,GPIO_PULLUP,0);
 gpio(GPIOA,GPIO_PIN_0,GPIO_MODE_ANALOG,GPIO_NOPULL,0);
 gpio(GPIOA,GPIO_PIN_9|GPIO_PIN_10,GPIO_MODE_AF_PP,GPIO_PULLUP,GPIO_AF7_USART1);
 gpio(GPIOC,GPIO_PIN_10|GPIO_PIN_11,GPIO_MODE_AF_PP,GPIO_PULLUP,GPIO_AF7_USART3);
 release_i2c_lines();
 gpio(GPIOB,GPIO_PIN_10,GPIO_MODE_AF_OD,GPIO_PULLUP,GPIO_AF4_I2C2);
 gpio(GPIOC,GPIO_PIN_12,GPIO_MODE_AF_OD,GPIO_PULLUP,GPIO_AF4_I2C2);
}

static void init_motor_pwm(void){
 htim4.Instance=TIM4;
 htim4.Init.Prescaler=0;
 htim4.Init.Period=4499;
 htim4.Init.CounterMode=TIM_COUNTERMODE_UP;
 ck(HAL_TIM_PWM_Init(&htim4));
 TIM_OC_InitTypeDef oc={0};
 oc.OCMode=TIM_OCMODE_PWM1;
 oc.OCPolarity=TIM_OCPOLARITY_HIGH;
 uint32_t ch[]={TIM_CHANNEL_1,TIM_CHANNEL_2,TIM_CHANNEL_3,TIM_CHANNEL_4};
 for(unsigned i=0;i<4;i++){ck(HAL_TIM_PWM_ConfigChannel(&htim4,&oc,ch[i]));
 ck(HAL_TIM_PWM_Start(&htim4,ch[i]));}
 board_stop();
}

static void init_encoders(void){
 htim3.Instance=TIM3;
 htim3.Init.Prescaler=89;
 htim3.Init.ClockDivision=TIM_CLOCKDIVISION_DIV4;
 htim3.Init.Period=65535;
 htim3.Init.CounterMode=TIM_COUNTERMODE_UP;
 ck(HAL_TIM_IC_Init(&htim3));
 TIM_IC_InitTypeDef ic={0};
 ic.ICPolarity=TIM_INPUTCHANNELPOLARITY_RISING;
 ic.ICSelection=TIM_ICSELECTION_DIRECTTI;
 ic.ICPrescaler=TIM_ICPSC_DIV1;
 /* Eight stable input samples at fDTS/32 reject short spikes during PWM. */
 ic.ICFilter=15;
 ck(HAL_TIM_IC_ConfigChannel(&htim3,&ic,TIM_CHANNEL_1));
 /* On the left also inspect B on the falling half-cycle to detect a stuck phase. */
 ic.ICPolarity=TIM_INPUTCHANNELPOLARITY_BOTHEDGE;
 ck(HAL_TIM_IC_ConfigChannel(&htim3,&ic,TIM_CHANNEL_2));
 irq(TIM3_IRQn);
}

static void init_sample_timer(void){
 htim7.Instance=TIM7;
 htim7.Init.Prescaler=8999;
 htim7.Init.Period=99;
 htim7.Init.CounterMode=TIM_COUNTERMODE_UP;
 ck(HAL_TIM_Base_Init(&htim7));
 irq(TIM7_IRQn);
}

static void init_i2c(void){
 hi2c2.Instance=I2C2;
 hi2c2.Init.ClockSpeed=400000;
 hi2c2.Init.DutyCycle=I2C_DUTYCYCLE_2;
 hi2c2.Init.AddressingMode=I2C_ADDRESSINGMODE_7BIT;
 ck(HAL_I2C_Init(&hi2c2));
}

static void init_serial_and_dma(void){
 uart(&huart1,USART1,460800);
 uart(&huart3,USART3,115200);
 lidar_dma.Instance=DMA2_Stream2;
 lidar_dma.Init.Channel=DMA_CHANNEL_4;
 lidar_dma.Init.Direction=DMA_PERIPH_TO_MEMORY;
 lidar_dma.Init.MemInc=DMA_MINC_ENABLE;
 lidar_dma.Init.PeriphDataAlignment=DMA_PDATAALIGN_BYTE;
 lidar_dma.Init.MemDataAlignment=DMA_MDATAALIGN_BYTE;
 lidar_dma.Init.Mode=DMA_CIRCULAR;
 lidar_dma.Init.Priority=DMA_PRIORITY_HIGH;
 ck(HAL_DMA_Init(&lidar_dma));
 __HAL_LINKDMA(&huart1,hdmarx,lidar_dma);
 bt_dma.Instance=DMA1_Stream3;
 bt_dma.Init.Channel=DMA_CHANNEL_4;
 bt_dma.Init.Direction=DMA_MEMORY_TO_PERIPH;
 bt_dma.Init.MemInc=DMA_MINC_ENABLE;
 bt_dma.Init.PeriphDataAlignment=DMA_PDATAALIGN_BYTE;
 bt_dma.Init.MemDataAlignment=DMA_MDATAALIGN_BYTE;
 bt_dma.Init.Mode=DMA_NORMAL;
 bt_dma.Init.Priority=DMA_PRIORITY_LOW;
 ck(HAL_DMA_Init(&bt_dma));
 __HAL_LINKDMA(&huart3,hdmatx,bt_dma);
 irq(DMA2_Stream2_IRQn);
 irq(DMA1_Stream3_IRQn);
 irq(USART1_IRQn);
 irq(USART3_IRQn);
}

static void init_potentiometer(void){
 adc.Instance=ADC1;
 adc.Init.ClockPrescaler=ADC_CLOCK_SYNC_PCLK_DIV4;
 adc.Init.Resolution=ADC_RESOLUTION_12B;
 adc.Init.DataAlign=ADC_DATAALIGN_RIGHT;
 adc.Init.NbrOfConversion=1;
 adc.Init.EOCSelection=ADC_EOC_SINGLE_CONV;
 ck(HAL_ADC_Init(&adc));
 ADC_ChannelConfTypeDef ac={0};
 ac.Channel=ADC_CHANNEL_0;
 ac.Rank=1;
 ac.SamplingTime=ADC_SAMPLETIME_144CYCLES;
 ck(HAL_ADC_ConfigChannel(&adc,&ac));
}
void board_start_io(void){ck(HAL_TIM_IC_Start_IT(&htim3,TIM_CHANNEL_1));
 ck(HAL_TIM_IC_Start_IT(&htim3,TIM_CHANNEL_2));
 ck(HAL_TIM_Base_Start_IT(&htim7));}

#if PART1_MODE
static void spawn(osThreadFunc_t fn,const char *name,osPriority_t priority){osThreadAttr_t a={.name=name,.stack_size=1024,.priority=priority};if(!osThreadNew(fn,0,&a))Error_Handler();}
void part1_init(void){board_stop();
#if PART1_MODE == 1
 spawn(p1_periodic_a,"10ms",osPriorityAboveNormal);spawn(p1_periodic_b,"50ms",osPriorityNormal);
#elif PART1_MODE == 2
 p1_queue=osMessageQueueNew(3,sizeof(uint32_t),0);if(!p1_queue)Error_Handler();spawn(p1_producer,"Producer20",osPriorityAboveNormal);spawn(p1_consumer,"Consumer47",osPriorityNormal);
#elif PART1_MODE == 3
 p1_sem=osSemaphoreNew(1,0,0);if(!p1_sem)Error_Handler();spawn(p1_semaphore_task,"IMU_sem_demo",osPriorityAboveNormal);board_start_io();
#elif PART1_MODE == 4
 const osMutexAttr_t a={.name="Inheritance",.attr_bits=osMutexPrioInherit};p1_mutex=osMutexNew(&a);if(!p1_mutex)Error_Handler();spawn(p1_low,"Low",osPriorityLow);spawn(p1_medium,"Medium",osPriorityNormal);spawn(p1_high,"High",osPriorityHigh);
#endif
}

#else
bool imu_configured;
static void create_sync_objects(void){
 const osMutexAttr_t ma={.name="I2C",.attr_bits=osMutexPrioInherit};
 i2c_mutex=osMutexNew(&ma);
    nav_mutex=osMutexNew(NULL);
    imu_sem=osSemaphoreNew(1,0,NULL);
 const osMessageQueueAttr_t qa={.name="Q_Lidar"},qb={.name="Q_Cmd"},qc={.name="Q_Path"};
 Q_Lidar=osMessageQueueNew(LIDAR_POOL,sizeof(Block),&qa);
    Q_Cmd=osMessageQueueNew(8,sizeof(Cmd),&qb);
    Q_Path=osMessageQueueNew(PATH_CAP,sizeof(Point),&qc);
 if(!i2c_mutex||!nav_mutex||!imu_sem||!Q_Lidar||!Q_Cmd||!Q_Path)Error_Handler();
}

static void create_navigation_tasks(void){
    const osThreadAttr_t ct={.name="Control",.stack_size=2048,.priority=osPriorityHigh1},it={.name="IMU",.stack_size=1536,.priority=osPriorityHigh},
 lt={.name="LiDAR",.stack_size=1536,.priority=osPriorityAboveNormal},rt={.name="BluetoothRX",.stack_size=1536,.priority=osPriorityAboveNormal1},
 pt={.name="Planner",.stack_size=3072,.priority=osPriorityNormal},ot={.name="OLED",.stack_size=1536,.priority=osPriorityBelowNormal},tt={.name="Telemetry",.stack_size=2048,.priority=osPriorityLow};
 threads[0]=osThreadNew(control_task,0,&ct);
    threads[1]=osThreadNew(imu_task,0,&it);
 threads[2]=osThreadNew(lidar_task,0,&lt);
    threads[3]=osThreadNew(rx_task,0,&rt);
 threads[4]=osThreadNew(planner_task,0,&pt);
    threads[5]=osThreadNew(oled_task,0,&ot);
    threads[6]=osThreadNew(telemetry_task,0,&tt);
 rx_thread=threads[3];
 for(unsigned k=0;k<7;k++)if(!threads[k])Error_Handler();
}

#endif
/* Debugger-visible result of the most recent standard health request. */
volatile uint8_t lidar_health_reply[10];
volatile uint32_t lidar_health_received, lidar_health_queries;
static bool lidar_reset_attempted;
bool lidar_restart(void){
 uint8_t cmd[]={0xA5,0x20},stop[]={0xA5,0x25};
 /* Stop any scan retained across MCU reset, drain old UART data, then expect descriptor. */
 if(HAL_UART_Transmit(&huart1,stop,2,20)!=HAL_OK)return false;
 if(HAL_UART_AbortReceive(&huart1)!=HAL_OK)return false;
 osDelay(30);__HAL_UART_CLEAR_OREFLAG(&huart1);
 uint8_t health_command[]={0xA5,0x52}, reply[10]={0};
 lidar_health_queries++;
 lidar_health_received=0;
 if(HAL_UART_Transmit(&huart1,health_command,sizeof health_command,20)==HAL_OK){
  for(unsigned i=0;i<sizeof reply;i++){
   if(HAL_UART_Receive(&huart1,&reply[i],1,40)!=HAL_OK)break;
   lidar_health_received=i+1;
  }
 }
 for(unsigned i=0;i<sizeof reply;i++)lidar_health_reply[i]=reply[i];
 const uint8_t error_header[]={0xA5,0x5A,3,0,0,0,6,2};
 if(lidar_health_received==sizeof reply && !memcmp(reply,error_header,sizeof error_header)){
  if(!lidar_reset_attempted){
   uint8_t reset[]={0xA5,0x40};
   lidar_reset_attempted=true;
   if(HAL_UART_Transmit(&huart1,reset,sizeof reset,20)!=HAL_OK)return false;
   osDelay(2000);
   __HAL_UART_CLEAR_OREFLAG(&huart1);
  }
  /* Next timed health check will confirm whether scanning can resume. */
  return true;
 }
 osMessageQueueReset(Q_Lidar);
 reset_lidar_pool();
 return HAL_UART_Receive_DMA(&huart1,dma_rx,2u*LIDAR_HALF)==HAL_OK && HAL_UART_Transmit(&huart1,cmd,2,20)==HAL_OK;
}
#if !PART1_MODE
static bool init_imu(void){
    uint8_t id=0;
    osDelay(100);
    return HAL_I2C_Mem_Read(&hi2c2,MPU_ADDR,0x75,1,&id,1,4)==HAL_OK
        && id==0x70 && regwrite(0x6B,0x01) && regwrite(0x1A,0x03)
        && regwrite(0x19,9) && regwrite(0x1B,0) && regwrite(0x1C,0);
}

/* Called by the IMU task with the shared OLED/IMU bus locked and motors stopped. */
bool board_recover_imu(void){
    if(HAL_I2C_DeInit(&hi2c2)!=HAL_OK)return false;
    __HAL_RCC_I2C2_FORCE_RESET();
    __HAL_RCC_I2C2_RELEASE_RESET();
    release_i2c_lines();
    gpio(GPIOB,GPIO_PIN_10,GPIO_MODE_AF_OD,GPIO_PULLUP,GPIO_AF4_I2C2);
    gpio(GPIOC,GPIO_PIN_12,GPIO_MODE_AF_OD,GPIO_PULLUP,GPIO_AF4_I2C2);
    return HAL_I2C_Init(&hi2c2)==HAL_OK && init_imu();
}

static void init_oled(void){
    uint8_t commands[]={0xAE,0xD5,0x80,0xA8,63,0xD3,0,0x40,0x8D,0x14,0x20,0,0xA1,0xC8,0xDA,0x12,0x81,0x7F,0xD9,0xF1,0xDB,0x40,0xA4,0xA6,0xAF};
    if(!OLED_ENABLE)return;
    osDelay(300);
    if(!oled_command(commands,sizeof commands))app_diag.oled_errors++;
}
#endif
/* The kernel must run before delays, queue reset and IRQ-to-task notifications.
   Only this thread accesses I2C until it creates the worker tasks. */
static void startup_task(void *arg){
    (void)arg;
#if PART1_MODE
    part1_init();
#else
    imu_configured=init_imu();
    if(!imu_configured){app_diag.imu_errors++;fail(F_IMU);}
    init_oled();
    if(!lidar_restart())fail(F_LIDAR);
    create_navigation_tasks();
    if(HAL_UART_Receive_IT(&huart3,&rx_byte,1)!=HAL_OK)fail(F_UART);
    board_start_io();
#endif
    osThreadExit();
}
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 16;
  RCC_OscInitStruct.PLL.PLLN = 360;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
  RCC_OscInitStruct.PLL.PLLR = 2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Activate the Over-Drive mode
  */
  if (HAL_PWREx_EnableOverDrive() != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

void Error_Handler(void){board_stop();__disable_irq();for(;;){}}
