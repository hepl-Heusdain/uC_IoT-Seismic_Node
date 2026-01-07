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
#include "math.h"
#include "lwip/sockets.h"
#include "lwip/netif.h"
#include "event_groups.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
#define LOG_MAX_STR_LEN		256UL
typedef struct{
	char buffer[LOG_MAX_STR_LEN];
	} logMail_t;

#define MSG_MAX_STR_LEN 	256UL
typedef struct{
	char buffer[LOG_MAX_STR_LEN];
	}	msgMail_t;

typedef struct{
	char ip[16];
	uint32_t last_seen;
	}	peer_t;

typedef enum{
  CLI_STATE_DISCONNECTED,
	CLI_STATE_CONNECTING,
	CLI_STATE_COMMUNICATE,
	CLI_STATE_ERROR_RECOVERY
	}	cliState_t;

typedef enum{
	SRV_STATE_OFFLINE,
	SRV_STATE_LISTENING,
	SRV_STATE_COMMUNICATE,
	SRV_STATE_ERROR_RECOVERY
	} srvState_t;

typedef enum{
	LST_STATE_OFFLINE,
	LST_STATE_LISTENING,
	LST_STATE_PROCESSING,
	LST_STATE_ERROR_RECOVERY
	}	lstState_t;

typedef enum{
	UDP_STATE_OFFLINE,
	UDP_STATE_BROADCASTING,
	UDP_STATE_ERROR_RECOVERY
	}	udpState_t;

typedef enum{
	MSG_TYPE_UNKNOWN = 0,
	MSG_TYPE_DATA,
	MSG_TYPE_PRESENCE,
	MSG_TYPE_ALERT
	} msgType_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define SYS_BIT_RUNNING 		(1<<0)
#define SYS_BIT_LINK_UP			(1<<1)

#define SYS_BTN_SIGNAL			0x01
#define BTN_DEBOUNCE_TIME  	200UL

#define UART_TX_SIGNAL	0x01

#define ARITH_AVG							0
#define ADC_BUF_READY					0x01
#define VCC										3.3f
#define ADC_RES								4095.0f
#define ZERO_G_BIAS 					1.65f
#define Z_BIAS								1.715f
#define SENSITIVITY						0.3f
#define ADC_CHANNELS 					3UL
#define SAMPLES_PER_CHANNEL 	10UL
#define ADC_SAMPLES						(SAMPLES_PER_CHANNEL * ADC_CHANNELS)
#define MOVING_AVR_WINDOW			10UL			// adcTask runs @ 10Hz -> 1s window = 10 items

#define LOG_MAIL_SIZE	16UL
#define MSG_MAIL_SIZE	16UL

#define HEARTBEAT_INTERVAL 	1000UL

#define BROADCAST_PORT  				12345UL
#define UDP_HEARTBEAT_INTERVAL 	10000UL
#define RETRY_INTERVAL    			2000UL
#define LINK_CHECK_INTERVAL			1000UL

#define TCP_PORT 							12345
#define MAX_TARGET_IPS				8
#define CONN_TIMEOUT_US 			200000UL
#define CONN_TIMEOUT_MS				200UL
#define PEER_TIMEOUT_MS				15000UL

#define DEVICE_ID			"nucleo-12"
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
#define waitForRunSignal()	\
	xEventGroupWaitBits(sysEventGroup, SYS_BIT_RUNNING, pdFALSE, pdTRUE, portMAX_DELAY)
#define waitForNetworkAvailable() \
    xEventGroupWaitBits(sysEventGroup, SYS_BIT_RUNNING | SYS_BIT_LINK_UP, pdFALSE, pdTRUE, portMAX_DELAY)
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

I2C_HandleTypeDef hi2c2;

SPI_HandleTypeDef hspi3;

TIM_HandleTypeDef htim6;

UART_HandleTypeDef huart3;
DMA_HandleTypeDef hdma_usart3_tx;

osThreadId defaultTaskHandle;
osThreadId logMessageTaskHandle;
osThreadId clientTaskHandle;
osThreadId serverTaskHandle;
osThreadId heartBeatTaskHandle;
osThreadId AdcConvertHandle;
osThreadId UDPHeartbeatHandle;
/* USER CODE BEGIN PV */
osThreadId linkMonitorTaskHandle;
osThreadId stackMonitorTaskHandle;
osThreadId broadcastListenerTaskHandle;
osThreadId JsonProcessingTaskHandle;

osMutexId ipConfigMutexHandle;
EventGroupHandle_t sysEventGroup;
static uint32_t last_btn_tick = 0;
	/* multi IP storage */
peer_t peerList[MAX_TARGET_IPS] = {0};
uint8_t ip_count = 0;

static const uint8_t TOTAL_SAMPLES = ADC_CHANNELS * SAMPLES_PER_CHANNEL;
static const float ACCEL_SCALE_FACTOR = VCC / (SAMPLES_PER_CHANNEL * ADC_RES * SENSITIVITY);
static const float ACCEL_OFFSET_XY = ZERO_G_BIAS / SENSITIVITY;
static const float ACCEL_OFFSET_Z = Z_BIAS / SENSITIVITY;
static const float INV_MOVING_AVG_WINDOW = 1.0f / MOVING_AVR_WINDOW;
uint16_t adcBuffer[ADC_SAMPLES];

osMailQId logMailHandle;
osMailQId msgMailHandle;

#if ARITH_AVG
float avg_gx = 0.0f;
float avg_gy = 0.0f;
float avg_gz = 0.0f;
#endif
float avg_sq_gx = 0.0f;
float avg_sq_gy = 0.0f;
float avg_sq_gz = 0.0f;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_USART3_UART_Init(void);
static void MX_ADC1_Init(void);
static void MX_TIM6_Init(void);
static void MX_I2C2_Init(void);
static void MX_SPI3_Init(void);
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
void msgProcess(const char* data);
void getJSONval(const char* json, const char* key, char* out_val, size_t max_len);
void prune_dead_peers(void);

void StartJsonProcessingTask(void const* argument);
void StartLinkMonitorTask(void const* argument);
void StartStackMonitorTask(void const* argument);
void StartBroadcastListenerTask(void const* argument);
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
  MX_I2C2_Init();
  MX_SPI3_Init();
  /* USER CODE BEGIN 2 */
  sysEventGroup = xEventGroupCreate();
  xEventGroupClearBits(sysEventGroup, SYS_BIT_RUNNING);
  /* USER CODE END 2 */

  /* USER CODE BEGIN RTOS_MUTEX */
  osMutexDef(ipConfigMutex);
  ipConfigMutexHandle = osMutexCreate(osMutex(ipConfigMutex));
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
  	/* Network messages mail queue */
  osMailQDef(msgMail, MSG_MAIL_SIZE, msgMail_t);
  msgMailHandle = osMailCreate(osMailQ(msgMail), NULL);
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* definition and creation of defaultTask */
  osThreadDef(defaultTask, StartDefaultTask, osPriorityNormal, 0, 256);
  defaultTaskHandle = osThreadCreate(osThread(defaultTask), NULL);

  /* definition and creation of logMessageTask */
  osThreadDef(logMessageTask, LogMessageTask, osPriorityNormal, 0, 128);
  logMessageTaskHandle = osThreadCreate(osThread(logMessageTask), NULL);

  /* definition and creation of clientTask */
  osThreadDef(clientTask, StartClientTask, osPriorityBelowNormal, 0, 512);
  clientTaskHandle = osThreadCreate(osThread(clientTask), NULL);

  /* definition and creation of serverTask */
  osThreadDef(serverTask, StartServerTask, osPriorityBelowNormal, 0, 512);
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
  osThreadDef(stackMonitorTask, StartStackMonitorTask, osPriorityLow, 0, 256);
  stackMonitorTaskHandle = osThreadCreate(osThread(stackMonitorTask), NULL);

  osThreadDef(linkMonitorTask, StartLinkMonitorTask, osPriorityLow, 0, 192);
  linkMonitorTaskHandle = osThreadCreate(osThread(linkMonitorTask), NULL);

  osThreadDef(broadcastListenerTask, StartBroadcastListenerTask, osPriorityBelowNormal, 0, 512);
  broadcastListenerTaskHandle = osThreadCreate(osThread(broadcastListenerTask), NULL);

  osThreadDef(JsonProcessingTask, StartJsonProcessingTask, osPriorityBelowNormal, 0, 256);
  JsonProcessingTaskHandle = osThreadCreate(osThread(JsonProcessingTask), NULL);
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
  * @brief I2C2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C2_Init(void)
{

  /* USER CODE BEGIN I2C2_Init 0 */

  /* USER CODE END I2C2_Init 0 */

  /* USER CODE BEGIN I2C2_Init 1 */

  /* USER CODE END I2C2_Init 1 */
  hi2c2.Instance = I2C2;
  hi2c2.Init.Timing = 0x20404768;
  hi2c2.Init.OwnAddress1 = 0;
  hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c2.Init.OwnAddress2 = 0;
  hi2c2.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c2) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c2, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c2, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C2_Init 2 */

  /* USER CODE END I2C2_Init 2 */

}

/**
  * @brief SPI3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI3_Init(void)
{

  /* USER CODE BEGIN SPI3_Init 0 */

  /* USER CODE END SPI3_Init 0 */

  /* USER CODE BEGIN SPI3_Init 1 */

  /* USER CODE END SPI3_Init 1 */
  /* SPI3 parameter configuration*/
  hspi3.Instance = SPI3;
  hspi3.Init.Mode = SPI_MODE_MASTER;
  hspi3.Init.Direction = SPI_DIRECTION_2LINES;
  hspi3.Init.DataSize = SPI_DATASIZE_4BIT;
  hspi3.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi3.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi3.Init.NSS = SPI_NSS_SOFT;
  hspi3.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_2;
  hspi3.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi3.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi3.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi3.Init.CRCPolynomial = 7;
  hspi3.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
  hspi3.Init.NSSPMode = SPI_NSS_PULSE_ENABLE;
  if (HAL_SPI_Init(&hspi3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI3_Init 2 */

  /* USER CODE END SPI3_Init 2 */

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
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Stream3_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream3_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream3_IRQn);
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
  __HAL_RCC_GPIOF_CLK_ENABLE();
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

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart){
	if(huart->Instance == USART3)
		osSignalSet(logMessageTaskHandle, UART_TX_SIGNAL);
	}

void appLog(const char* fmt, ...){
	  /* Request a block of memory from pre-allocated pool, no timeout */
	logMail_t* mail = (logMail_t*)osMailAlloc(logMailHandle, 0);
	if (mail == NULL)		return;			// Pool full, dropping log
	va_list args;
	va_start(args, fmt);
	vsnprintf(mail->buffer, LOG_MAX_STR_LEN, fmt, args);
	va_end(args);
	osMailPut(logMailHandle, mail);
	}

void msgProcess(const char* data){
	msgMail_t* mail = (msgMail_t*)osMailAlloc(msgMailHandle, 0);
	if(mail == NULL){
		appLog("[MSG] Mail queue full, dropping message\r\n");
		return;	}
	strncpy(mail->buffer, data, MSG_MAX_STR_LEN-1);
	mail->buffer[MSG_MAX_STR_LEN-1] = '\0';
	osMailPut(msgMailHandle, mail);
	}

void StartStackMonitorTask(void const* argument){
	appLog("[SYS] Stack Monitor Task Started\r\n");
	while(1){
		waitForRunSignal();
			/* Log High Water Marks */
		appLog("[STK] Free words:\r\n\tDef:%u\r\n\tLog:%u\r\n\tAdc:%u\r\n\tUDP:%u\r\n\tSTK:%u\r\n\tCLI:%u\r\n\tSRV:%u\r\n\tNET:%u\r\n\tLST:%u\r\n\tJSN:%u\r\n\tLED:%u\r\n",
					(unsigned int)uxTaskGetStackHighWaterMark(defaultTaskHandle),
					(unsigned int)uxTaskGetStackHighWaterMark(logMessageTaskHandle),
					(unsigned int)uxTaskGetStackHighWaterMark(AdcConvertHandle),
					(unsigned int)uxTaskGetStackHighWaterMark(UDPHeartbeatHandle),
					(unsigned int)uxTaskGetStackHighWaterMark(stackMonitorTaskHandle),
					(unsigned int)uxTaskGetStackHighWaterMark(clientTaskHandle),
					(unsigned int)uxTaskGetStackHighWaterMark(serverTaskHandle),
					(unsigned int)uxTaskGetStackHighWaterMark(linkMonitorTaskHandle),
					(unsigned int)uxTaskGetStackHighWaterMark(broadcastListenerTaskHandle),
					(unsigned int)uxTaskGetStackHighWaterMark(JsonProcessingTaskHandle),
					(unsigned int)uxTaskGetStackHighWaterMark(heartBeatTaskHandle));
		osDelay(120000);
		}
	}

void StartLinkMonitorTask(void const* argument){
	appLog("[SYS] Link Monitor Task Started\r\n");
		/* Initial Delay to let LwIP startup */
	osDelay(2000);
	while(1){
		waitForRunSignal();
		if(netif_is_link_up(netif_default)){
			if(!(xEventGroupGetBits(sysEventGroup) & SYS_BIT_LINK_UP)){
				xEventGroupSetBits(sysEventGroup, SYS_BIT_LINK_UP);
				appLog("[NET] LINK UP. Network Services Enabled\r\n");	}
			}
		else{
			if(xEventGroupGetBits(sysEventGroup) & SYS_BIT_LINK_UP){
				xEventGroupClearBits(sysEventGroup, SYS_BIT_LINK_UP);
				appLog("[NET] LINK DOWN. Network Services Paused\r\n");	}
			}
		prune_dead_peers();
		osDelay(LINK_CHECK_INTERVAL);
		}
	}

void prune_dead_peers(void){
	osMutexWait(ipConfigMutexHandle, osWaitForever);
	uint32_t now = HAL_GetTick();
	for(int i = 0; i < ip_count; ){
		if((now - peerList[i].last_seen) > PEER_TIMEOUT_MS){
			appLog("[TTL] Peer timeout (pruned): %s\r\n", peerList[i].ip);
			for(int j = i; j < ip_count-1; j++)		peerList[j] = peerList[j+1];			// Shift remaining elements down
			memset(&peerList[ip_count-1], 0, sizeof(peer_t));			// Clear last element
			ip_count--;	}
		else		i++;	}
	osMutexRelease(ipConfigMutexHandle);
	}

void JSONsubstring(const char* json, const char* key, char* out_val, size_t max_len){
	char searchKey[32];
	snprintf(searchKey, sizeof(searchKey), "\"%s\"", key);
	char* pos = strstr(json, searchKey);			// Search key position in JSON
		/* Return if key doesn't exist */
	if(!pos){
		out_val[0] = '\0';
		return;	}
		/* move past key and find colon */
	pos += strlen(searchKey);
	if(!(pos=strchr(pos, ':'))){
		out_val[0] = '\0';
		return;	}
	pos++;
		/* Skip whitespace */
	while((*pos ==  ' ' || *pos == '\"' || *pos == '\t') && *pos != '\0')		pos++;
		/* Copy until closing symbol */
	size_t i = 0;
	while(*pos != '\0' && *pos != '\"' && *pos != ',' && *pos != '}' && i < max_len-1)		out_val[i++] = *pos++;
	out_val[i] = '\0';
	}

void StartJsonProcessingTask(void const* argument){
	char tempVal_buf[32];
	char id_buf[32];
	char ip_buf[16];
	msgType_t currMsgType;
	osEvent evt;
	appLog("[MSG] Network JSON message processing online\r\n");

	while(1){
		if ((evt = osMailGet(msgMailHandle, osWaitForever)).status == osEventMail){
			msgMail_t* mail = (msgMail_t*)evt.value.p;
			if (mail != NULL){
				mail->buffer[sizeof(mail->buffer)-1] = '\0';
				currMsgType = MSG_TYPE_UNKNOWN;
					/* Message type determination */
				JSONsubstring(mail->buffer, "type", tempVal_buf, sizeof(tempVal_buf));
				if(strcmp(tempVal_buf, "data") == 0)		currMsgType = MSG_TYPE_DATA;
				else if (strcmp(tempVal_buf, "presence") == 0)		currMsgType = MSG_TYPE_PRESENCE;

					/* Message processing */
				switch(currMsgType){
				case MSG_TYPE_PRESENCE:
					JSONsubstring(mail->buffer, "id", id_buf, sizeof(id_buf));
					JSONsubstring(mail->buffer, "ip", ip_buf, sizeof(ip_buf));
						/* Validate received IP address */
					struct sockaddr_in sa_check;
					if(strlen(ip_buf) > 0 && inet_pton(AF_INET, ip_buf, &(sa_check.sin_addr)) == 1){
						osMutexWait(ipConfigMutexHandle, osWaitForever);
							/* check if peer exists/update timestamp */
						int found_idx = -1;
						for(int i = 0; i < ip_count; i++)
							if(strncmp(peerList[i].ip, ip_buf, 16) == 0){
								found_idx = i;
								break;	}
							/* update known peer timestamp */
						if(found_idx >=0)		peerList[found_idx].last_seen = HAL_GetTick();
						else if(ip_count < MAX_TARGET_IPS){
							strncpy(peerList[ip_count].ip, ip_buf, 16);
							peerList[ip_count].ip[15] = '\0';
							peerList[ip_count].last_seen = HAL_GetTick();
							ip_count++;
							appLog("[MSG] Found peer: %s @ %s\r\n", id_buf, ip_buf);	}
						osMutexRelease(ipConfigMutexHandle);	}
					else if (strlen(ip_buf) > 0)		appLog("[MSG] Invalid IP, ignored: %s\r\n", ip_buf);
					break;

				case MSG_TYPE_ALERT:
					appLog("[MSG] Quake alert signaled on broadcast\r\n");
					break;

				default:
					appLog("[MSG] Message type unknown: %s\r\n", tempVal_buf);
					break;
					}
				osMailFree(msgMailHandle, mail);
				}
			}
		}
	}


void StartBroadcastListenerTask(void const * argument){
	int sock = -1;
	struct sockaddr_in bind_addr = {0};
	struct sockaddr_in rx_addr;
	char buf[256];
	struct pollfd fds[1];

	bind_addr.sin_family = AF_INET;
	bind_addr.sin_port = htons(BROADCAST_PORT);
	bind_addr.sin_addr.s_addr = INADDR_ANY;
	lstState_t state = LST_STATE_OFFLINE;
	appLog("[LST] Broadcast Listener Started\r\n");

	while(1){
		switch(state){
		case LST_STATE_OFFLINE:
			waitForNetworkAvailable();
				/* Create socket */
			sock = socket(AF_INET, SOCK_DGRAM, 0);
			if(sock < 0){
				appLog("[LST] Socket create failed\r\n");
				state = LST_STATE_ERROR_RECOVERY;
				break;	}
				/* Bind to broadcast port */
			if(bind(sock, (struct sockaddr*)&bind_addr, sizeof(bind_addr)) < 0){
				appLog("[LST] Socket bind failed\r\n");
				state = LST_STATE_ERROR_RECOVERY;
				break;	}

			fcntl(sock, F_SETFL, fcntl(sock, F_GETFL, 0) | O_NONBLOCK);			// Set socket to non-blocking
				/* Setup poll structure */
			fds[0].fd = sock;
			fds[0].events = POLLIN;
			appLog("[LST] Listening on UDP %lu\r\n", BROADCAST_PORT);
			state = LST_STATE_LISTENING;

		case LST_STATE_LISTENING:
				/* Check both RUNNING and LINK_UP bits to recycle socket on pause/link down */
			EventBits_t mask = SYS_BIT_RUNNING | SYS_BIT_LINK_UP;
			if((xEventGroupGetBits(sysEventGroup) & mask) != mask){
				appLog("[LST] Recycling socket\r\n");
				state = LST_STATE_ERROR_RECOVERY;
				break;	}
				/* Poll with timeout */
			int ret = poll(fds, 1, CONN_TIMEOUT_MS);
			if(ret < 0){
				appLog("[LST] Poll error\r\n");
				state = LST_STATE_ERROR_RECOVERY;
				break;	}
			if(ret == 0)		break;
			if(fds[0].revents & POLLIN){
				socklen_t addr_len = sizeof(rx_addr);
				int len = recvfrom(sock, buf, sizeof(buf)-1, 0, (struct sockaddr*)&rx_addr, &addr_len);
				if(len > 0){
					buf[len] = '\0';
					state = LST_STATE_PROCESSING;	}
				else		break;	}

		case LST_STATE_PROCESSING:
			msgProcess(buf);			// Forward to processing task
				/* Go back to listening */
			state = LST_STATE_LISTENING;
			break;

		case LST_STATE_ERROR_RECOVERY:
			if (sock >= 0) {
				close(sock);
				sock = -1;	}
      osDelay(RETRY_INTERVAL);
      state = LST_STATE_OFFLINE;
			break;
			}
		}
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
  			appLog("[SYS] User Pause Request\r\n");
  				/* clear peer list */
  			osMutexWait(ipConfigMutexHandle, osWaitForever);
  			ip_count = 0;
  			memset(peerList, 0, sizeof(peerList));
  			osMutexRelease(ipConfigMutexHandle);
  			appLog("[SYS] Peer list flushed\r\n");
  			}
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
				if(HAL_UART_Transmit_DMA(&huart3, (uint8_t*)mail->buffer, strlen(mail->buffer)) == HAL_OK)
					osSignalWait(UART_TX_SIGNAL, osWaitForever);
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
	struct sockaddr_in serv_addr = {0};
	struct pollfd fds[1];
	int sock = -1;
	int ret;
	char buf[256];			// Unified buffer for TX/RX
	char target_ip_local[16];
	int ip_idx = 0;			// local index for IP list
	serv_addr.sin_family = AF_INET;
	serv_addr.sin_port = htons(TCP_PORT);
	cliState_t state = CLI_STATE_DISCONNECTED;
	appLog("[CLI] Client Task Started\r\n");

  while(1){
    switch(state){
		case CLI_STATE_DISCONNECTED:
			waitForNetworkAvailable();
			osMutexWait(ipConfigMutexHandle, osWaitForever);
			if(ip_count == 0){
				osMutexRelease(ipConfigMutexHandle);
				appLog("[CLI] No peers found, yet...\r\n");
				ip_idx = 0;
				osDelay(UDP_HEARTBEAT_INTERVAL);
				break;	}
			if(ip_idx >= ip_count)		ip_idx = 0;
			if(ip_idx == 0){
				osMutexRelease(ipConfigMutexHandle);			// release mutex when sleeping
				appLog("[CLI] Peers found. Accumulating data (60s)...\r\n");
				osDelay(60000);
				osMutexWait(ipConfigMutexHandle, osWaitForever);
					/* re-verify ip count aster sleep */
				if(ip_count == 0){
					osMutexRelease(ipConfigMutexHandle);
					break;	}
				}
				/* get current target IP */
			strncpy(target_ip_local, peerList[ip_idx].ip, 16);
			target_ip_local[15] = '\0';
			ip_idx++;
			osMutexRelease(ipConfigMutexHandle);
			serv_addr.sin_addr.s_addr = inet_addr(target_ip_local);
				/* Create non-blocking socket */
      if ((sock = socket(AF_INET, SOCK_STREAM, 0)) < 0) {
				appLog("[CLI] Socket creation failed\r\n");
				state = CLI_STATE_ERROR_RECOVERY;
      	break;	}
      fcntl(sock, F_SETFL, fcntl(sock, F_GETFL, 0) | O_NONBLOCK);
      	/* Initiate connection */
      ret = connect(sock, (struct sockaddr*)&serv_addr, sizeof(serv_addr));
      if(ret == 0){
      	state = CLI_STATE_COMMUNICATE;			// Immediate connection
      	break;	}
      else if(ret < 0 && errno == EINPROGRESS)		state = CLI_STATE_CONNECTING;
      else{
      	appLog("[CLI] Connection failed, errno %d\r\n", errno);
      	state = CLI_STATE_ERROR_RECOVERY;
      	break;	}

		case CLI_STATE_CONNECTING:
			fds[0].fd = sock;
			fds[0].events = POLLOUT;			// wait for writable state
			ret = poll(fds, 1, CONN_TIMEOUT_MS);
			if(ret == 0){
				appLog("[CLI] Connection timeout, retrying...\r\n");
				state = CLI_STATE_ERROR_RECOVERY;	}
			else if(ret < 0){
				appLog("[CLI] Poll error during connect\r\n");
				state = CLI_STATE_ERROR_RECOVERY;	}
			else{
					/* check error flag */
				int so_error = 0;
				socklen_t len = sizeof(so_error);
				getsockopt(sock, SOL_SOCKET, SO_ERROR, &so_error, &len);

				if(so_error == 0 && (fds[0].revents & POLLOUT)){
					appLog("[CLI] Connected to %s\r\n", target_ip_local);
					state = CLI_STATE_COMMUNICATE;	}
				else{
          appLog("[CLI] Connect failed, so_error %d\r\n", so_error);
          state = CLI_STATE_ERROR_RECOVERY;	}
				}
			break;

		case CLI_STATE_COMMUNICATE:
				/* send data */
			snprintf(buf, sizeof(buf), "RMS: X=%.2f Y=%.2f Z=%.2f\r\n", avg_sq_gx, avg_sq_gy, avg_sq_gz);
			if (send(sock, buf, strlen(buf), 0) < 0) {
				appLog("[CLI] Send error \r\n");
				state = CLI_STATE_ERROR_RECOVERY;
				break;	}
				/* Non-blocking Receive */
			fds[0].fd = sock;
			fds[0].events = POLLIN;
			ret = poll(fds, 1, CONN_TIMEOUT_MS);
			if(ret > 0){
				if(fds[0].revents & POLLIN){
					int len = recv(sock, buf, sizeof(buf)-1, 0);
					if(len > 0){
						buf[len] = '\0';
						msgProcess(buf);	}
					else		appLog("[CLI] Peer closed\r\n");	}
				}
			else if(ret == 0)		appLog("[CLI] Rx Timeout\r\n");
			else		appLog("[CLI] Poll error (Rx)\r\n");
			state = CLI_STATE_ERROR_RECOVERY;			// close after one transaction

		case CLI_STATE_ERROR_RECOVERY:
			if (sock >= 0) {
				close(sock);
				sock = -1;	}
			state = CLI_STATE_DISCONNECTED;
			osDelay(RETRY_INTERVAL);
			break;
    	}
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
	int listen_sock = -1;
	int client_sock = -1;
	struct sockaddr_in serv_addr = {0};
	struct sockaddr_in client_addr = {0};
	char buf[256];
	srvState_t state = SRV_STATE_OFFLINE;
	appLog("[SRV] Server Task Online\r\n");

  while(1){
		switch(state){
		case SRV_STATE_OFFLINE:
			waitForNetworkAvailable();
			listen_sock = socket(AF_INET, SOCK_STREAM, 0);
			if(listen_sock < 0){
				appLog("[SRV] Socket create failed\r\n");
				state = SRV_STATE_ERROR_RECOVERY;
				break;	}
				/* Allow immediate port reuse */
			int opt = 1;
			setsockopt(listen_sock, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));
			fcntl(listen_sock, F_SETFL, fcntl(listen_sock, F_GETFL, 0) | O_NONBLOCK);			// Set non-blocking
      serv_addr.sin_family = AF_INET;
      serv_addr.sin_addr.s_addr = INADDR_ANY;
      serv_addr.sin_port = htons(TCP_PORT);

      if(bind(listen_sock, (struct sockaddr*)&serv_addr, sizeof(serv_addr)) < 0){
      	appLog("[SRV] Bind Failed\r\n");
      	state = SRV_STATE_ERROR_RECOVERY;
      	break;	}
      if(listen(listen_sock, 1) < 0){
      	appLog("[SRV] Listen Failed\r\n");
      	state = SRV_STATE_ERROR_RECOVERY;
      	break;	}
      appLog("[SRV] Listening on port %d\r\n", TCP_PORT);
      state = SRV_STATE_LISTENING;
      break;

		case SRV_STATE_LISTENING:
				/* Check both RUNNING and LINK_UP bits to recycle socket on pause/link down */
			EventBits_t mask = SYS_BIT_RUNNING | SYS_BIT_LINK_UP;
			if((xEventGroupGetBits(sysEventGroup) & mask) != mask){
				appLog("[SRV] Recycling socket\r\n");
				state = SRV_STATE_ERROR_RECOVERY;
				break;	}
      fd_set read_fds;
      struct timeval timeout = { .tv_usec = CONN_TIMEOUT_US };
      FD_ZERO(&read_fds);
      FD_SET(listen_sock, &read_fds);

      if(select(listen_sock + 1, &read_fds, NULL, NULL, &timeout) > 0){
      	socklen_t addr_len = sizeof(client_addr);
      	client_sock = accept(listen_sock, (struct sockaddr*)&client_addr, &addr_len);
      	if(client_sock >= 0){
      		char peer_ip[16];
      		inet_ntop(AF_INET, &client_addr.sin_addr, peer_ip, sizeof(peer_ip));
      			/* Set peer socket to non-blocking for communication */
      		fcntl(client_sock, F_SETFL, fcntl(client_sock, F_GETFL, 0) | O_NONBLOCK);
      		appLog("[SRV] Peer connected: %s\r\n", peer_ip);
      		state = SRV_STATE_COMMUNICATE;	}
      	}
      break;

		case SRV_STATE_COMMUNICATE:
			fd_set comm_fds;
			struct timeval comm_timeout = { .tv_usec = CONN_TIMEOUT_US };
			FD_ZERO(&comm_fds);
			FD_SET(client_sock, &comm_fds);

			if(select(client_sock + 1, &comm_fds, NULL, NULL, &comm_timeout) > 0){
				int len = recv(client_sock, buf, sizeof(buf) - 1, 0);
				if(len > 0){
					msgProcess(buf);			// Formward to processing task

						/* Reply */
					const char* reply = "{\"type\": \"okay\"}";
					send(client_sock, reply, strlen(reply), 0);	}
				if(len <= 0){
					close(client_sock);
					client_sock = -1;
					state = SRV_STATE_LISTENING;
					break;	}
				}
			else{
        appLog("[SRV] Comm Timeout/Idle\r\n");
        close(client_sock);
        client_sock = -1;
        state = SRV_STATE_LISTENING;
				}
			break;

		case SRV_STATE_ERROR_RECOVERY:
      if(listen_sock >= 0){
      	close(listen_sock);
      	listen_sock = -1; }
      if(client_sock >= 0){
      	close(client_sock);
      	client_sock = -1;	}
      osDelay(RETRY_INTERVAL);
      state = SRV_STATE_OFFLINE;
      break;
			}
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
	uint16_t sum_x, sum_y, sum_z;
	float inst_gx, inst_gy, inst_gz;

	static float hist_x[MOVING_AVR_WINDOW] = {0};
	static float hist_y[MOVING_AVR_WINDOW] = {0};
	static float hist_z[MOVING_AVR_WINDOW] = {0};
	uint8_t hist_idx = 0;
#if ARITH_AVG
	static float win_sum_x = 0;
	static float win_sum_y = 0;
	static float win_sum_z = 0;
#endif
	static float win_sq_sum_x = 0;
	static float win_sq_sum_y = 0;
	static float win_sq_sum_z = 0;

	while(1){
		waitForRunSignal();
		if (osSignalWait(ADC_BUF_READY, osWaitForever).status == osEventSignal){
			sum_x = sum_y = sum_z = 0;
			for(int i = 0; i < SAMPLES_PER_CHANNEL; i++){
				sum_x += adcBuffer[i*ADC_CHANNELS];
				sum_y += adcBuffer[i*ADC_CHANNELS+1];
				sum_z += adcBuffer[i*ADC_CHANNELS+2];	}

			inst_gx = ((float)sum_x * ACCEL_SCALE_FACTOR) - ACCEL_OFFSET_XY;
			inst_gy = ((float)sum_y * ACCEL_SCALE_FACTOR) - ACCEL_OFFSET_XY;
			inst_gz = ((float)sum_z * ACCEL_SCALE_FACTOR) - ACCEL_OFFSET_Z;
#if ARITH_AVG
			win_sum_x -= hist_x[hist_idx];
			win_sum_y -= hist_y[hist_idx];
			win_sum_z -= hist_z[hist_idx];
#endif
			win_sq_sum_x -= hist_x[hist_idx] * hist_x[hist_idx];
			win_sq_sum_y -= hist_y[hist_idx] * hist_y[hist_idx];
			win_sq_sum_z -= hist_z[hist_idx] * hist_z[hist_idx];

			hist_x[hist_idx] = inst_gx;
			hist_y[hist_idx] = inst_gy;
			hist_z[hist_idx] = inst_gz;
#if ARITH_AVG
			win_sum_x += hist_x[hist_idx];
			win_sum_y += hist_y[hist_idx];
			win_sum_z += hist_z[hist_idx];
#endif
			win_sq_sum_x += hist_x[hist_idx] * hist_x[hist_idx];
			win_sq_sum_y += hist_y[hist_idx] * hist_y[hist_idx];
			win_sq_sum_z += hist_z[hist_idx] * hist_z[hist_idx];

			hist_idx++;
			if(hist_idx >= MOVING_AVR_WINDOW)
				hist_idx = 0;

#if ARITH_AVG
			avg_gx = win_sum_x * INV_MOVING_AVG_WINDOW;
			avg_gy = win_sum_y * INV_MOVING_AVG_WINDOW;
			avg_gz = win_sum_z * INV_MOVING_AVG_WINDOW;
#endif
			avg_sq_gx = sqrtf(win_sq_sum_x * INV_MOVING_AVG_WINDOW);
			avg_sq_gy = sqrtf(win_sq_sum_y * INV_MOVING_AVG_WINDOW);
			avg_sq_gz = sqrtf(win_sq_sum_z * INV_MOVING_AVG_WINDOW);

				/* /!\ Thread stack size must be increased by 128 is using this function */
			//appLog("[ADC] X:%.2f Y:%.2f Z:%.2f\r\n", avg_sq_gx, avg_sq_gy, avg_sq_gz);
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
	struct sockaddr_in broadcast_addr = {0};
	char json_buf[256];
	int broadcast_enable = 1;

		/* Configure target broadcast address and port */
	broadcast_addr.sin_family = AF_INET;
	broadcast_addr.sin_port = htons(BROADCAST_PORT);
	broadcast_addr.sin_addr.s_addr = IPADDR_BROADCAST;	// 255.255.255.255
	udpState_t state = UDP_STATE_OFFLINE;
  uint32_t previousWakeTime;
  appLog("[UDP] UDP heartbeat service ready\r\n");

	while(1){
		switch(state){
		case UDP_STATE_OFFLINE:
			waitForNetworkAvailable();
			sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
			if(sock < 0){
				state = UDP_STATE_ERROR_RECOVERY;
				appLog("[UDP] Socket create fail, retrying...\r\n");
				break;	}
			if(setsockopt(sock, SOL_SOCKET, SO_BROADCAST, &broadcast_enable, sizeof(broadcast_enable)) < 0){
				state = UDP_STATE_ERROR_RECOVERY;
				appLog("[UDP] setsockopt fail, retrying...\r\n");
				break;	}
			appLog("[UDP] UDP heartbeat service online\r\n");
			state = UDP_STATE_BROADCASTING;
			previousWakeTime = osKernelSysTick();

		case UDP_STATE_BROADCASTING:
				/* Check both RUNNING and LINK_UP bits to recycle socket on pause/link down */
			EventBits_t mask = SYS_BIT_RUNNING | SYS_BIT_LINK_UP;
			if((xEventGroupGetBits(sysEventGroup) & mask) != mask){
				appLog("[UDP] Recycling socket\r\n");
				state = UDP_STATE_ERROR_RECOVERY;
				break;	}
			snprintf(json_buf, sizeof(json_buf), "{\"type\": \"presence\",\"id\": \"%s\",\"ip\": \"192.168.1.191\",\"timestamp\": \"2025-10-02T08:21:01Z\"}", DEVICE_ID);
			if(sendto(sock, json_buf, (size_t)strlen(json_buf), 0, (struct sockaddr*)&broadcast_addr, sizeof(broadcast_addr)) < 0){
				appLog("[UDP] Send error - recycling socket\r\n");
				state = UDP_STATE_ERROR_RECOVERY;
				break;	}
			osDelayUntil(&previousWakeTime, UDP_HEARTBEAT_INTERVAL);
			break;

		case UDP_STATE_ERROR_RECOVERY:
			if (sock >= 0) {
				close(sock);
				sock = -1;	}
			state = UDP_STATE_OFFLINE;
			osDelay(RETRY_INTERVAL);
			break;
			}
		}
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
