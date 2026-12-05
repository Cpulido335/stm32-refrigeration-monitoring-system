/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @author         : Cael P.
  * @brief          : NodeB - Supervisor Node
  *
  * @details        : main.c file for supervisor node in refrigeration monitoring system RTOS+CAN project
  * 				  implementins CAN bus message reception, heartbeat monitoring, fault reporting,
  *                   compressor operating status detection, and UART telemetry.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

#define FLATLINE_THRESHOLD_MS 2000 //2000ms, assumes 1000hz tick rate
#define COMPRESSOR_STATUS_ON_THRESHOLD 6.0f //if above 6 then its on
#define COMPRESSOR_STATUS_OFF_THRESHOLD 3.0f //if below 3 its off, if between 3.0 and 6.0 its weak


//ERROR CODES
#define ERR_ADXL345_INIT_FAILED 3
#define ERR_ADXL345_READ_FAILED 4
#define ERR_ADXL345_CONFIGURE_INTERRUPT_FAILED 5
#define ERR_TEMP_SENSOR_PLAUSIBILITY_CHECK_FAILED 7
#define ERR_RFFT_INIT_FAILED 12
#define ERR_FFT_THREAD_FLAGS_WAIT_FAILED 13
#define ERR_RMS_THREAD_FLAGS_WAIT_FAILED 14
#define ERR_HAL_I2C_INIT_FAILED 20
#define ERR_HAL_ADC_INIT_FAILED 30
#define ERR_HAL_ADC_CONFIG_CHANNEL_FAILED 31
#define ERR_HAL_UART_INIT_FAILED 40
#define ERR_HAL_RCC_OSC_CONFIG_FAILED 51
#define ERR_HAL_RCC_CLOCK_CONFIG_FAILED 52
#define ERR_HAL_CAN_START_FAILED 60
#define ERR_HAL_CAN_CONFIG_FAILED 61
#define ERR_HAL_CAN_TX_TIMEOUT 62
#define ERR_HAL_CAN_TX_FAILED  63

//CAN IDs
#define CAN_ID_ERR_CODE 0b00000000000 //0
#define CAN_ID_NODEA_HEARTBEAT 0b00000000011 //3
#define CAN_ID_SENSOR1_FARENHEIT 0b00001010001 //81
#define CAN_ID_SENSOR2_FARENHEIT 0b00001010010 //82
#define CAN_ID_SENSOR3_FARENHEIT 0b00001010011 //83
#define CAN_ID_SENSOR4_FARENHEIT 0b00001010100 //84
#define CAN_ID_SENSOR1_VOLTAGE 0b00001011011 //91
#define CAN_ID_SENSOR2_VOLTAGE 0b00001011100 //92
#define CAN_ID_SENSOR3_VOLTAGE 0b00001011101 //93
#define CAN_ID_SENSOR4_VOLTAGE 0b00001011110 //94
#define CAN_ID_SENSOR1_R2 0b00001100101 //101
#define CAN_ID_SENSOR2_R2 0b00001100110 //102
#define CAN_ID_SENSOR3_R2 0b00001100111 //103
#define CAN_ID_SENSOR4_R2 0b00001101000 //104
#define CAN_ID_STRONGEST_VIBRATION_FREQUENCY 0b00001101111 //111
#define CAN_ID_VIBRATION_RMS 0b00001110000 //112
#define CAN_ID_NODEA_UPTIME_MS 0b00001111000 //120

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
CAN_HandleTypeDef hcan1;

UART_HandleTypeDef huart2;

/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for handleCANMessages */
osThreadId_t handleCANMessagesHandle;
const osThreadAttr_t handleCANMessages_attributes = {
  .name = "handleCANMessages",
  .stack_size = 1024 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for displayStatsUART */
osThreadId_t displayStatsUARTHandle;
const osThreadAttr_t displayStatsUART_attributes = {
  .name = "displayStatsUART",
  .stack_size = 1024 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for UARTMutex */
osMutexId_t UARTMutexHandle;
const osMutexAttr_t UARTMutex_attributes = {
  .name = "UARTMutex"
};
/* USER CODE BEGIN PV */

bool nodeA_HeartbeatDetected = false;
int nodeA_error_code;
uint32_t nodeA_uptime = 0;

float tempSensor1_R2;
float tempSensor2_R2;
float tempSensor3_R2;
float tempSensor4_R2;

float tempSensor1_VoltageOut;
float tempSensor2_VoltageOut;
float tempSensor3_VoltageOut;
float tempSensor4_VoltageOut;

float tempSensor1_Farenheit;
float tempSensor2_Farenheit;
float tempSensor3_Farenheit;
float tempSensor4_Farenheit;

float peakFrequency = 0;
float vibrationRMS = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_CAN1_Init(void);
static void MX_USART2_UART_Init(void);
void StartDefaultTask(void *argument);
void StartHandleCANMessages(void *argument);
void StartDisplayStatsUART(void *argument);

/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void NodeA_Error_Handler(int error_code)
{
	const char *msg;
	char unknown_msg[64];


	switch (error_code)
	{
		case ERR_ADXL345_INIT_FAILED:
			msg = "NODE_A ERROR 3: ADXL345 initialization failed\r\n";
			break;

		case ERR_ADXL345_READ_FAILED:
			msg = "NODE_A ERROR 4: ADXL345 read failed\r\n";
			break;

		case ERR_ADXL345_CONFIGURE_INTERRUPT_FAILED:
			msg = "NODE_A ERROR 5: ADXL345 interrupt configuration failed\r\n";
			break;

		case ERR_TEMP_SENSOR_PLAUSIBILITY_CHECK_FAILED:
			msg = "NODE_A ERROR 7: Temperature sensor plausibility check failed\r\n";
			break;

		case ERR_RFFT_INIT_FAILED:
			msg = "NODE_A ERROR 12: RFFT initialization failed\r\n";
			break;

		case ERR_FFT_THREAD_FLAGS_WAIT_FAILED:
			msg = "NODE_A ERROR 13: FFT thread flags wait failed\r\n";
			break;

		case ERR_RMS_THREAD_FLAGS_WAIT_FAILED:
			msg = "NODE_A ERROR 14: RMS thread flags wait failed\r\n";
		    break;

		case ERR_HAL_I2C_INIT_FAILED:
			msg = "NODE_A ERROR 20: HAL I2C initialization failed\r\n";
			break;

		case ERR_HAL_ADC_INIT_FAILED:
			msg = "NODE_A ERROR 30: HAL ADC initialization failed\r\n";
			break;

		case ERR_HAL_ADC_CONFIG_CHANNEL_FAILED:
			msg = "NODE_A ERROR 31: HAL ADC channel configuration failed\r\n";
			break;

		case ERR_HAL_UART_INIT_FAILED:
			msg = "NODE_A ERROR 40: HAL UART initialization failed\r\n";
			break;

		case ERR_HAL_RCC_OSC_CONFIG_FAILED:
			msg = "NODE_A ERROR 51: RCC oscillator configuration failed\r\n";
			break;

		case ERR_HAL_RCC_CLOCK_CONFIG_FAILED:
			msg = "NODE_A ERROR 52: RCC clock configuration failed\r\n";
			break;

		case ERR_HAL_CAN_START_FAILED:
		    msg = "NODE_A ERROR 60: CAN startup failed\r\n";
		    break;

		case ERR_HAL_CAN_CONFIG_FAILED:
		    msg = "NODE_A ERROR 61: CAN filter configuration failed\r\n";
		    break;

		case ERR_HAL_CAN_TX_TIMEOUT:
		    msg = "NODE_A ERROR 62: CAN transmit mailbox timeout\r\n";
		    break;

		case ERR_HAL_CAN_TX_FAILED:
		    msg = "NODE_A ERROR 63: CAN message enqueue failed\r\n";
		    break;

		default:
			snprintf(unknown_msg, sizeof(unknown_msg),"ERROR %d: Unknown error\r\n", error_code);
			msg = unknown_msg;
			break;
	}

	//Only attempt UART if it has been initialized and is ready.
	if (huart2.Instance == USART2 && huart2.gState == HAL_UART_STATE_READY)
	{
		(void)HAL_UART_Transmit(&huart2, (uint8_t *)msg, (uint16_t)strlen(msg), 100);//(void) is to get rid of the return value
	}


}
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
  MX_CAN1_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  CAN_FilterTypeDef filter = {0};

  filter.FilterActivation = ENABLE;
  filter.FilterBank = 0;
  filter.SlaveStartFilterBank = 14;
  filter.FilterFIFOAssignment = CAN_FILTER_FIFO0;
  filter.FilterMode = CAN_FILTERMODE_IDMASK;
  filter.FilterScale = CAN_FILTERSCALE_32BIT;
  filter.FilterIdHigh = 0;
  filter.FilterIdLow = 0;
  filter.FilterMaskIdHigh = 0;
  filter.FilterMaskIdLow = 0;

  if (HAL_CAN_ConfigFilter(&hcan1, &filter) != HAL_OK)
  {
      Error_Handler();
  }

  if (HAL_CAN_Start(&hcan1) != HAL_OK)
  {
      Error_Handler();
  }
  /* USER CODE END 2 */

  /* Init scheduler */
  osKernelInitialize();
  /* Create the mutex(es) */
  /* creation of UARTMutex */
  UARTMutexHandle = osMutexNew(&UARTMutex_attributes);

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* creation of handleCANMessages */
  handleCANMessagesHandle = osThreadNew(StartHandleCANMessages, NULL, &handleCANMessages_attributes);

  /* creation of displayStatsUART */
  displayStatsUARTHandle = osThreadNew(StartDisplayStatsUART, NULL, &displayStatsUART_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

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
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 100;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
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

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief CAN1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_CAN1_Init(void)
{

  /* USER CODE BEGIN CAN1_Init 0 */

  /* USER CODE END CAN1_Init 0 */

  /* USER CODE BEGIN CAN1_Init 1 */

  /* USER CODE END CAN1_Init 1 */
  hcan1.Instance = CAN1;
  hcan1.Init.Prescaler = 5;
  hcan1.Init.Mode = CAN_MODE_NORMAL;
  hcan1.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan1.Init.TimeSeg1 = CAN_BS1_7TQ;
  hcan1.Init.TimeSeg2 = CAN_BS2_2TQ;
  hcan1.Init.TimeTriggeredMode = DISABLE;
  hcan1.Init.AutoBusOff = DISABLE;
  hcan1.Init.AutoWakeUp = DISABLE;
  hcan1.Init.AutoRetransmission = DISABLE;
  hcan1.Init.ReceiveFifoLocked = DISABLE;
  hcan1.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN1_Init 2 */

  /* USER CODE END CAN1_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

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

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : LD2_Pin */
  GPIO_InitStruct.Pin = LD2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LD2_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN 5 */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END 5 */
}

/* USER CODE BEGIN Header_StartHandleCANMessages */
/**
* @brief Function implementing the handleCANMessages thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartHandleCANMessages */
void StartHandleCANMessages(void *argument)
{
  /* USER CODE BEGIN StartHandleCANMessages */
    CAN_RxHeaderTypeDef RxHeader;
    uint8_t RxData[8];
    float receivedValue;
    uint32_t lastHeartbeatTick = 0;

    /* Infinite loop */
    for (;;)
    {
    	if (nodeA_HeartbeatDetected && (osKernelGetTickCount() - lastHeartbeatTick >= FLATLINE_THRESHOLD_MS))
    	{
    	    nodeA_HeartbeatDetected = false;
    	    nodeA_uptime = 0;
    	}

        if (HAL_CAN_GetRxFifoFillLevel(&hcan1, CAN_RX_FIFO0) == 0)
        {
            osDelay(1);
            continue;
        }

        if (HAL_CAN_GetRxMessage(&hcan1, CAN_RX_FIFO0, &RxHeader, RxData) != HAL_OK)
        {
            Error_Handler();
        }

        //Only process standard CAN data frames containing a 4-byte float
        if (RxHeader.IDE != CAN_ID_STD || RxHeader.RTR != CAN_RTR_DATA || RxHeader.DLC != 4)
        {
            continue;
        }

        memcpy(&receivedValue, RxData, sizeof(receivedValue));

        switch (RxHeader.StdId)
        {

			case CAN_ID_ERR_CODE: //0 NODE A SENT AN ERROR CODE THROUGH ITS ERROR HANLDER
				 memcpy(&nodeA_error_code, RxData, sizeof(nodeA_error_code));
				 NodeA_Error_Handler(nodeA_error_code);
				 break;


			//NodeA heartbeat with uptime
			case CAN_ID_NODEA_HEARTBEAT: //3
			    memcpy(&nodeA_uptime, RxData, sizeof(nodeA_uptime));
			    lastHeartbeatTick = osKernelGetTickCount();
			    nodeA_HeartbeatDetected = true;
			    break;


			//Temperature readings
			case CAN_ID_SENSOR1_FARENHEIT: //81
				tempSensor1_Farenheit = receivedValue;
				break;

			case CAN_ID_SENSOR2_FARENHEIT: //82
				tempSensor2_Farenheit = receivedValue;
				break;

			case CAN_ID_SENSOR3_FARENHEIT: //83
				tempSensor3_Farenheit = receivedValue;
				break;

			case CAN_ID_SENSOR4_FARENHEIT: //84
				tempSensor4_Farenheit = receivedValue;
				break;

			//Voltage readings
			case CAN_ID_SENSOR1_VOLTAGE: //91
				tempSensor1_VoltageOut = receivedValue;
				break;

			case CAN_ID_SENSOR2_VOLTAGE: //92
				tempSensor2_VoltageOut = receivedValue;
				break;

			case CAN_ID_SENSOR3_VOLTAGE: //93
				tempSensor3_VoltageOut = receivedValue;
				break;

			case CAN_ID_SENSOR4_VOLTAGE: //94
				tempSensor4_VoltageOut = receivedValue;
				break;

			//Thermistor resistance readings
			case CAN_ID_SENSOR1_R2: //101
				tempSensor1_R2 = receivedValue;
				break;

			case CAN_ID_SENSOR2_R2: //102
				tempSensor2_R2 = receivedValue;
				break;

			case CAN_ID_SENSOR3_R2: //103
				tempSensor3_R2 = receivedValue;
				break;

			case CAN_ID_SENSOR4_R2: //104
				tempSensor4_R2 = receivedValue;
				break;

			//Strongest vibration frequency
			case CAN_ID_STRONGEST_VIBRATION_FREQUENCY: //111
				peakFrequency = receivedValue;
				break;

			//RMS
			case CAN_ID_VIBRATION_RMS: //112
				vibrationRMS = receivedValue;
				break;


//			//NodeA uptime
//			case CAN_ID_NODEA_UPTIME_MS: //120 TODO deprecated in favor of heartbeat message
//				memcpy(&nodeA_uptime, RxData, sizeof(nodeA_uptime));
//				break;

			default:
				break;
        }

    }

  /* USER CODE END StartHandleCANMessages */
}

/* USER CODE BEGIN Header_StartDisplayStatsUART */
/**
* @brief Function implementing the displayStatsUART thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartDisplayStatsUART */
void StartDisplayStatsUART(void *argument)
{
  /* USER CODE BEGIN StartDisplayStatsUART */
  /* Infinite loop */
  for(;;)
  {
	  char msg[128];

	  osMutexAcquire(UARTMutexHandle, osWaitForever);

	  snprintf(msg, sizeof(msg), "Voltage1: %.3f V" " Resistance1: %.2f ohms" " Temperature1: %.2f F\r\n",  tempSensor1_VoltageOut, tempSensor1_R2, tempSensor1_Farenheit);
	  HAL_UART_Transmit(&huart2, (uint8_t *)msg, strlen(msg), 100);


	  snprintf(msg, sizeof(msg), "Voltage2: %.3f V" " Resistance2: %.2f ohms" " Temperature2: %.2f F\r\n", tempSensor2_VoltageOut, tempSensor2_R2, tempSensor2_Farenheit);
	  HAL_UART_Transmit(&huart2, (uint8_t *)msg, strlen(msg), 100);


	  snprintf(msg, sizeof(msg), "Voltage3: %.3f V" " Resistance3: %.2f ohms" " Temperature3: %.2f F\r\n", tempSensor3_VoltageOut, tempSensor3_R2, tempSensor3_Farenheit);
	  HAL_UART_Transmit(&huart2, (uint8_t *)msg, strlen(msg), 100);


	  snprintf(msg, sizeof(msg), "Voltage4: %.3f V" " Resistance4: %.2f ohms" " Temperature4: %.2f F\r\n", tempSensor4_VoltageOut, tempSensor4_R2, tempSensor4_Farenheit);
	  HAL_UART_Transmit(&huart2, (uint8_t *)msg, strlen(msg), 100);


	  if (vibrationRMS >= COMPRESSOR_STATUS_ON_THRESHOLD)
	  {
	      snprintf(msg, sizeof(msg), "Compressor status: ON\r\n");
	  }
	  else if (vibrationRMS <= COMPRESSOR_STATUS_OFF_THRESHOLD)
	  {
	      snprintf(msg, sizeof(msg), "Compressor status: OFF\r\n");
	  }
	  else //between two thresholds
	  {
	      snprintf(msg, sizeof(msg), "Compressor status: WEAK VIBRATION\r\n");
	  }

	  HAL_UART_Transmit(&huart2, (uint8_t *)msg, strlen(msg), 100);


	  snprintf(msg, sizeof(msg), "Strongest vibration frequency: %.2f Hz\r\n", peakFrequency);
	  HAL_UART_Transmit(&huart2, (uint8_t *)msg, strlen(msg), 1000);

	  snprintf(msg, sizeof(msg), "RMS: %.3f\r\n", vibrationRMS);
	  HAL_UART_Transmit(&huart2, (uint8_t *)msg, strlen(msg), 1000);


	  snprintf(msg, sizeof(msg), "Node_A heartbeat detected: %s\r\n", nodeA_HeartbeatDetected ? "true" : "false");
	  HAL_UART_Transmit(&huart2, (uint8_t *)msg, strlen(msg), 100);

	  snprintf(msg, sizeof(msg), "Node_A uptime: %.1f seconds\r\n", nodeA_uptime / 1000.0f);
	  HAL_UART_Transmit(&huart2, (uint8_t *)msg, strlen(msg), 100);

	  //check stack usage
	  uint32_t freeStack = osThreadGetStackSpace(osThreadGetId());
	  snprintf(msg, sizeof(msg), "Minimum free stack: %lu bytes\r\n", (unsigned long)freeStack);
	  HAL_UART_Transmit(&huart2, (uint8_t *)msg, strlen(msg), 100);


	  osMutexRelease(UARTMutexHandle);

	  osDelay(5000); //wait every 5 seconds
  }
  /* USER CODE END StartDisplayStatsUART */
}

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM7 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM7)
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
