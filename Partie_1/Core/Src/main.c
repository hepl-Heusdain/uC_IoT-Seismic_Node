/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "cmsis_os.h"
#include "lwip.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "string.h"
#include "stdio.h"
#include "stdarg.h"
#include "lwip/sockets.h"
#include "lwip/netif.h"
#include "event_groups.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
#define LOG_MAX_STR_LEN		128
typedef struct{
	char buffer[LOG_MAX_STR_LEN];
	} logMail_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define SYS_BIT_RUNNING 	(1<<0)
#define SYS_BTN_SIGNAL		0x01
#define BTN_DEBOUNCE_TIME  200

#define ADC_BUF_READY	0x01
#define VCC						3.3f
#define ADC_RES				4095.0f
#define ZERO_G_BIAS 	1.65f
#define Z_BIAS				1.715f
#define SENSITIVITY		0.3f
#define ADC_CHANNELS 					3
#define SAMPLES_PER_CHANNEL 	10
#define TOTAL_SAMPLES 				(ADC_CHANNELS * SAMPLES_PER_CHANNEL)

#define LOG_MAIL_SIZE	16

#define HEARTBEAT_INTERVAL 	1000

#define BROADCAST_PORT  				12345
#define UDP_HEARTBEAT_INTERVAL 	30000
#define RETRY_INTERVAL    			15000
#define LINK_CHECK_INTERVAL			5000

#define DEVICE_ID			"nucleo-12"
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
#define waitForRunSignal()		xEventGroupWaitBits(sysEventGroup, SYS_BIT_RUNNING, pdFALSE, pdTRUE, portMAX_DELAY)
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

TIM_HandleTypeDef htim6;

UART_HandleTypeDef huart3;

osThreadId defaultTaskHandle;
osThreadId logMessageTaskHandle;
osThreadId clientTaskHandle;
osThreadId serverTaskHandle;
osThreadId heartBeatTaskHandle;
osThreadId AdcConvertHandle;
osThreadId UDPHeartbeatHandle;
osMutexId uartMutexHandle;
/* USER CODE BEGIN PV */
EventGroupHandle_t sysEventGroup;
static uint32_t last_btn_tick = 0;

uint16_t adcBuffer[TOTAL_SAMPLES];

osMailQId logMailHandle;

osThreadId stackMonitorTaskHandle;

float latest_gx = 0.0f;
float latest_gy = 0.0f;
float latest_gz = 0.0f;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_USART3_UART_Init(void);
static void MX_ADC1_Init(void);
static void MX_TIM6_Init(void);
void StartDefaultTask(void const * argument);
void LogMessageTask(void const * argument);
void StartClientTask(void const * argument);
void StartServerTask(void const * argument);
void StartHeartBeatTask(void const * argument);
void StartAdcConvert(void const * argument);
void StartUDPHeartbeat(void const * argument);

/* USER CODE BEGIN PFP */
void appLog(const char* fmt, ...);
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef* hadc);
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin);

void StartStackMonitorTask(void const* argument);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_USART3_UART_Init();
  MX_ADC1_Init();
  MX_TIM6_Init();
  /* USER CODE BEGIN 2 */
  sysEventGroup = xEventGroupCreate();
  xEventGroupClearBits(sysEventGroup, SYS_BIT_RUNNING);
  /* USER CODE END 2 */

  /* Create the mutex(es) */
  /* definition and creation of uartMutex */
  osMutexDef(uartMutex);
  uartMutexHandle = osMutexCreate(osMutex(uartMutex));

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */

  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
    /* Log Mail Queue */
  osMailQDef(logMail, LOG_MAIL_SIZE, logMail_t);
  logMailHandle = osMailCreate(osMailQ(logMail), NULL);
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* definition and creation of defaultTask */
  osThreadDef(defaultTask, StartDefaultTask, osPriorityNormal, 0, 256);
  defaultTaskHandle = osThreadCreate(osThread(defaultTask), NULL);

  /* definition and creation of logMessageTask */
  osThreadDef(logMessageTask, LogMessageTask, osPriorityNormal, 0, 128);
  logMessageTaskHandle = osThreadCreate(osThread(logMessageTask), NULL);

  /* definition and creation of clientTask */
  osThreadDef(clientTask, StartClientTask, osPriorityBelowNormal, 0, 256);
  clientTaskHandle = osThreadCreate(osThread(clientTask), NULL);

  /* definition and creation of serverTask */
  osThreadDef(serverTask, StartServerTask, osPriorityBelowNormal, 0, 256);
  serverTaskHandle = osThreadCreate(osThread(serverTask), NULL);

  /* definition and creation of heartBeatTask */
  osThreadDef(heartBeatTask, StartHeartBeatTask, osPriorityIdle, 0, 64);
  heartBeatTaskHandle = osThreadCreate(osThread(heartBeatTask), NULL);

  /* definition and creation of AdcConvert */
  osThreadDef(AdcConvert, StartAdcConvert, osPriorityNormal, 0, 128);
  AdcConvertHandle = osThreadCreate(osThread(AdcConvert), NULL);

  /* definition and creation of UDPHeartbeat */
  osThreadDef(UDPHeartbeat, StartUDPHeartbeat, osPriorityIdle, 0, 320);
  UDPHeartbeatHandle = osThreadCreate(osThread(UDPHeartbeat), NULL);

  /* USER CODE BEGIN RTOS_THREADS */
  osThreadSuspend(UDPHeartbeatHandle);			// Suspending task to wait for network stack initialization

  osThreadDef(stackMonitorTask, StartStackMonitorTask, osPriorityLow, 0, 256);
  stackMonitorTaskHandle = osThreadCreate(osThread(stackMonitorTask), NULL);
  /* USER CODE END RTOS_THREADS */

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI|RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 216;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 2;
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

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_7) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Configure the global features of the ADC (Clock, Resolution, Data Alignment and number of conversion)
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = ADC_SCAN_ENABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
  hadc1.Init.ExternalTrigConv = ADC_EXTERNALTRIGCONV_T6_TRGO;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 3;
  hadc1.Init.DMAContinuousRequests = ENABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SEQ_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_3;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_3CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_10;
  sConfig.Rank = ADC_REGULAR_RANK_2;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_13;
  sConfig.Rank = ADC_REGULAR_RANK_3;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief TIM6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM6_Init(void)
{

  /* USER CODE BEGIN TIM6_Init 0 */

  /* USER CODE END TIM6_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM6_Init 1 */

  /* USER CODE END TIM6_Init 1 */
  htim6.Instance = TIM6;
  htim6.Init.Prescaler = 108-1;
  htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim6.Init.Period = 10000-1;
  htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim6) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim6, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM6_Init 2 */

  /* USER CODE END TIM6_Init 2 */

}

/**
  * @brief USART3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART3_UART_Init(void)
{

  /* USER CODE BEGIN USART3_Init 0 */

  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */

  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 115200;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  huart3.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart3.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA2_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA2_Stream0_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream0_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream0_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, LD1_Pin|LD3_Pin|LD2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(USB_PowerSwitchOn_GPIO_Port, USB_PowerSwitchOn_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : USER_Btn_Pin */
  GPIO_InitStruct.Pin = USER_Btn_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(USER_Btn_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : LD1_Pin LD3_Pin LD2_Pin */
  GPIO_InitStruct.Pin = LD1_Pin|LD3_Pin|LD2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : SYSbtn_Pin */
  GPIO_InitStruct.Pin = SYSbtn_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(SYSbtn_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : USB_PowerSwitchOn_Pin */
  GPIO_InitStruct.Pin = USB_PowerSwitchOn_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(USB_PowerSwitchOn_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : USB_OverCurrent_Pin */
  GPIO_InitStruct.Pin = USB_OverCurrent_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(USB_OverCurrent_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : USB_SOF_Pin USB_ID_Pin USB_DM_Pin USB_DP_Pin */
  GPIO_InitStruct.Pin = USB_SOF_Pin|USB_ID_Pin|USB_DM_Pin|USB_DP_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF10_OTG_FS;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : USB_VBUS_Pin */
  GPIO_InitStruct.Pin = USB_VBUS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(USB_VBUS_GPIO_Port, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI0_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(EXTI0_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin){
	if (GPIO_Pin == SYSbtn_Pin){
		uint32_t current_tick = HAL_GetTick();
		if ((current_tick - last_btn_tick) > BTN_DEBOUNCE_TIME) {
			osSignalSet(defaultTaskHandle, SYS_BTN_SIGNAL);
			last_btn_tick = current_tick;
			}
		}
//	appLog("[SYS] External Interrupt Triggered\r\n");
	}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef* hadc){
	if (hadc->Instance == ADC1)
		osSignalSet(AdcConvertHandle, ADC_BUF_READY);
	}

void appLog(const char* fmt, ...){
	if (logMailHandle == NULL)
		return;

	  /* Request a block of memory from pre-allocated pool, no timeout */
	logMail_t* mail = (logMail_t*)osMailAlloc(logMailHandle, 0);
	if (mail == NULL)
		return;			// Pool full, dropping log

	va_list args;
	va_start(args, fmt);
	vsnprintf(mail->buffer, LOG_MAX_STR_LEN, fmt, args);
	va_end(args);

	osMailPut(logMailHandle, mail);
	}

void StartStackMonitorTask(void const* argument){
	appLog("[SYS] Stack Monitor Task Started\r\n");
	while(1){
		osDelay(10000);
			/* Log High Water Marks */
		appLog("[STK] Free words:\r\n\tDef:%u\r\n\tLog:%u\r\n\tAdc:%u\r\n\tUDP:%u\r\n\tSTK:%u\r\n",
					(unsigned int)uxTaskGetStackHighWaterMark(defaultTaskHandle),
					(unsigned int)uxTaskGetStackHighWaterMark(logMessageTaskHandle),
					(unsigned int)uxTaskGetStackHighWaterMark(AdcConvertHandle),
					(unsigned int)uxTaskGetStackHighWaterMark(UDPHeartbeatHandle),
					(unsigned int)uxTaskGetStackHighWaterMark(stackMonitorTaskHandle));	}
	}
/* USER CODE END 4 */

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void const * argument)
{
  /* init code for LWIP */
  MX_LWIP_Init();
  /* USER CODE BEGIN 5 */
  appLog("[SYS] LWIP Initialized\r\n");
  osThreadResume(UDPHeartbeatHandle);			// Starting UDP Heartbeat task now that network stack is ready

  HAL_ADC_Start_DMA(&hadc1, (uint32_t*)adcBuffer, TOTAL_SAMPLES);
  HAL_TIM_Base_Start(&htim6);
  appLog("[SYS] Data Acquisition Started\r\n");

  while(1){
  	if(osSignalWait(SYS_BTN_SIGNAL, osWaitForever).status == osEventSignal){
  		EventBits_t currentBits = xEventGroupGetBits(sysEventGroup);

  		if(currentBits & SYS_BIT_RUNNING){
  			xEventGroupClearBits(sysEventGroup, SYS_BIT_RUNNING);
  			HAL_TIM_Base_Stop(&htim6);
  			HAL_GPIO_WritePin(GPIOB, LD1_Pin | LD2_Pin | LD3_Pin, GPIO_PIN_RESET);
  			appLog("[SYS] User Pause Request\r\n"); 	}
  		else{
  			xEventGroupSetBits(sysEventGroup, SYS_BIT_RUNNING);
  			HAL_TIM_Base_Start(&htim6);
  			appLog("[SYS] User Resume Request\r\n"); 	}
  		}
  	}
  /* USER CODE END 5 */
}

/* USER CODE BEGIN Header_LogMessageTask */
/**
* @brief Function implementing the logMessageTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_LogMessageTask */
void LogMessageTask(void const * argument)
{
  /* USER CODE BEGIN LogMessageTask */
	osEvent evt;
	appLog("[SYS] MailQ Logging Online\r\n");

	while(1){
		if ((evt = osMailGet(logMailHandle, osWaitForever)).status == osEventMail){
			logMail_t* mail = (logMail_t*)evt.value.p;
			if (mail != NULL){
				osMutexWait(uartMutexHandle, osWaitForever);
				HAL_UART_Transmit(&huart3, (uint8_t*)mail->buffer, strlen(mail->buffer), 200);
				osMutexRelease(uartMutexHandle);
				osMailFree(logMailHandle, mail);	}
			}
		}
  /* USER CODE END LogMessageTask */
}

/* USER CODE BEGIN Header_StartClientTask */
/**
* @brief Function implementing the clientTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartClientTask */
void StartClientTask(void const * argument)
{
  /* USER CODE BEGIN StartClientTask */
  while(1){
  	waitForRunSignal();
    osDelay(1000);
  	}
  /* USER CODE END StartClientTask */
}

/* USER CODE BEGIN Header_StartServerTask */
/**
* @brief Function implementing the serverTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartServerTask */
void StartServerTask(void const * argument)
{
  /* USER CODE BEGIN StartServerTask */
  while(1){
  	waitForRunSignal();
    osDelay(1000);
  	}
  /* USER CODE END StartServerTask */
}

/* USER CODE BEGIN Header_StartHeartBeatTask */
/**
* @brief Function implementing the heartBeatTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartHeartBeatTask */
void StartHeartBeatTask(void const * argument)
{
  /* USER CODE BEGIN StartHeartBeatTask */
	while(1){
			waitForRunSignal();
			HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
			osDelay(HEARTBEAT_INTERVAL);
		}
  /* USER CODE END StartHeartBeatTask */
}

/* USER CODE BEGIN Header_StartAdcConvert */
/**
* @brief Function implementing the AdcConvertion thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartAdcConvert */
void StartAdcConvert(void const * argument)
{
  /* USER CODE BEGIN StartAdcConvert */
	float sumx, sumy, sumz;

	while(1){
		waitForRunSignal();
		if (osSignalWait(ADC_BUF_READY, osWaitForever).status == osEventSignal){
			sumx = sumy = sumz = 0;
			for(int i = 0; i < SAMPLES_PER_CHANNEL; i++){
				sumx += (float)adcBuffer[i*ADC_CHANNELS];
				sumy += (float)adcBuffer[i*ADC_CHANNELS+1];
				sumz += (float)adcBuffer[i*ADC_CHANNELS+2];	}

			latest_gx = (((sumx/SAMPLES_PER_CHANNEL)*VCC)/ADC_RES - ZERO_G_BIAS)/SENSITIVITY;
			latest_gy = (((sumy/SAMPLES_PER_CHANNEL)*VCC)/ADC_RES - ZERO_G_BIAS)/SENSITIVITY;
			latest_gz = (((sumz/SAMPLES_PER_CHANNEL)*VCC)/ADC_RES - Z_BIAS)/SENSITIVITY;

			// appLog("[ADC] X:%.2f Y:%.2f Z:%.2f\r\n", gx, gy, gz);
			HAL_GPIO_TogglePin(GPIOB, LD1_Pin);
			}
		}
  /* USER CODE END StartAdcConvert */
}

/* USER CODE BEGIN Header_StartUDPHeartbeat */
/**
* @brief Function implementing the UDPHeartbeat thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartUDPHeartbeat */
void StartUDPHeartbeat(void const * argument)
{
  /* USER CODE BEGIN StartUDPHeartbeat */
	int sock = -1;
	struct sockaddr_in broadcast_addr;
	char json_buf[256];
	int broadcast_enable = 1;

		/* Configure target broadcast address and port */
	memset(&broadcast_addr, 0, sizeof(broadcast_addr));
	broadcast_addr.sin_family = AF_INET;
	broadcast_addr.sin_port = htons(BROADCAST_PORT);
	broadcast_addr.sin_addr.s_addr = IPADDR_BROADCAST;	// 255.255.255.255

  	/* Settle Delay: Give the PHY chip time to start up after reset */
  osDelay(2000);

	while(1){
		waitForRunSignal();
			/* Check link status before attempting to create/configure socket */
		if (!netif_is_link_up(netif_default)) {
			appLog("[NET] Link down - waiting for cable...\r\n");
			if (sock >= 0) {
				close(sock);
				sock = -1; 	}
			osDelay(LINK_CHECK_INTERVAL);
			continue;	}

			/* Ensure socket is initialized and configured */
		while(sock < 0){
				/* Create UDP Socket */
			sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
			if (sock >= 0){
					/* Enable broadcast option */
				if(setsockopt(sock, SOL_SOCKET, SO_BROADCAST, &broadcast_enable, sizeof(broadcast_enable)) < 0){
					appLog("[NET] Setsockopt fail, retrying...\r\n");
					close(sock);
					sock = -1;	}
				else 	appLog("[NET] UDP Heartbeat Service Online\r\n");	}
			else 	appLog("[NET] Socket create fail, retrying...\r\n");
			if (sock < 0) 	osDelay(RETRY_INTERVAL); 	}

    	/* Build JSON message dynamically */
    	/* Note: Timestamp is mocked for now as we don't have a configured RTC/SNTP yet */
		snprintf(json_buf, sizeof(json_buf),
        "{\n"
        "  \"type\": \"presence\",\n"
        "  \"id\": \"%s\",\n"
				"  \"ip\": \"192.168.1.191\",\n"
				"  \"timestamp\": \"2025-10-02T08:21:01Z\"\n"
        "}",
        DEVICE_ID);

			/* Perform UDP broadcast */
		if (sendto(sock, json_buf, (size_t)strlen(json_buf), 0, (struct sockaddr *)&broadcast_addr, sizeof(broadcast_addr)) < 0){
			appLog("[NET] Send error - recycling socket\r\n");
			close(sock);
			sock = -1;	}

		osDelay(UDP_HEARTBEAT_INTERVAL); 	}
  /* USER CODE END StartUDPHeartbeat */
}

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM1 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM1)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
