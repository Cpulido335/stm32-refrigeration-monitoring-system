/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @author         : Cael P.
  * @brief          : NodeA - Acquisition Node
  *
  * @details        : main.c file for acquisition node in refrigeration monitoring system RTOS+CAN project
  * 				  Implements thermistor temperature acquisition,
  *                   ADXL345 vibration sampling, FFT frequency analysis,
  *                   RMS vibration calculation, and CAN bus communication.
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
#include <math.h>
#include "adxl345_driver.h"
#include "arm_math.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define ADXL345_DATA_READY_FLAG  (1U << 0)  //0x01
#define AXIS_SELECTED_FLAG (1U << 1)  //0x02
#define AXIS_RESELECT_REQUEST_FLAG (1U << 2) //0x04
#define ADXL345_MAX_READ_ATTEMPTS 3

//VIBRATION SAMPLING
#define VIBRATION_FRAME_SIZE 1024U
#define SAMPLE_RATE_HZ 400.0f

//FFT
#define FFT_FRAME_READY_FLAG (1U << 0)
#define FFT_PI 3.14159265358979323846f

//RMS
#define RMS_FRAME_READY_FLAG (1U << 0)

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
#define CAN_ID_NODEA_UPTIME_MS 0b00001111000 //120 //Deprecated in favor of heartbeat

#define AXIS_NOT_SELECTED 0
#define AXIS_IS_SELECTED 1
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/

/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

ADC_HandleTypeDef hadc1;

CAN_HandleTypeDef hcan1;

I2C_HandleTypeDef hi2c1;

UART_HandleTypeDef huart2;

/* Definitions for readSensor1 */
osThreadId_t readSensor1Handle;
const osThreadAttr_t readSensor1_attributes = {
  .name = "readSensor1",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for readSensor2 */
osThreadId_t readSensor2Handle;
const osThreadAttr_t readSensor2_attributes = {
  .name = "readSensor2",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for readSensor3 */
osThreadId_t readSensor3Handle;
const osThreadAttr_t readSensor3_attributes = {
  .name = "readSensor3",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for readSensor4 */
osThreadId_t readSensor4Handle;
const osThreadAttr_t readSensor4_attributes = {
  .name = "readSensor4",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for blinkLED */
osThreadId_t blinkLEDHandle;
const osThreadAttr_t blinkLED_attributes = {
  .name = "blinkLED",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for displayStatsUART */
osThreadId_t displayStatsUARTHandle;
const osThreadAttr_t displayStatsUART_attributes = {
  .name = "displayStatsUART",
  .stack_size = 1024 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for sensorsPlausibilityCheck */
osThreadId_t sensorsPlausibilityCheckHandle;
const osThreadAttr_t sensorsPlausibilityCheck_attributes = {
  .name = "sensorsPlausibilityCheck",
  .stack_size = 1024 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for sampleVibrationADXL345 */
osThreadId_t sampleVibrationADXL345Handle;
const osThreadAttr_t sampleVibrationADXL345_attributes = {
  .name = "sampleVibrationADXL345",
  .stack_size = 1024 * 4,
  .priority = (osPriority_t) osPriorityHigh,
};
/* Definitions for findStrongestVibrationAxisADXL3 */
osThreadId_t findStrongestVibrationAxisADXL3Handle;
const osThreadAttr_t findStrongestVibrationAxisADXL3_attributes = {
  .name = "findStrongestVibrationAxisADXL3",
  .stack_size = 1024 * 4,
  .priority = (osPriority_t) osPriorityHigh,
};
/* Definitions for displayVibrationBufferUART */
osThreadId_t displayVibrationBufferUARTHandle;
const osThreadAttr_t displayVibrationBufferUART_attributes = {
  .name = "displayVibrationBufferUART",
  .stack_size = 1024 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for FFT_VibrationBuffer */
osThreadId_t FFT_VibrationBufferHandle;
const osThreadAttr_t FFT_VibrationBuffer_attributes = {
  .name = "FFT_VibrationBuffer",
  .stack_size = 1024 * 4,
  .priority = (osPriority_t) osPriorityHigh,
};
/* Definitions for sendMessagesCAN */
osThreadId_t sendMessagesCANHandle;
const osThreadAttr_t sendMessagesCAN_attributes = {
  .name = "sendMessagesCAN",
  .stack_size = 1024 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for calculateRMSVibrationFrame */
osThreadId_t calculateRMSVibrationFrameHandle;
const osThreadAttr_t calculateRMSVibrationFrame_attributes = {
  .name = "calculateRMSVibrationFrame",
  .stack_size = 1024 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for ADC1Mutex */
osMutexId_t ADC1MutexHandle;
const osMutexAttr_t ADC1Mutex_attributes = {
  .name = "ADC1Mutex"
};
/* Definitions for UARTMutex */
osMutexId_t UARTMutexHandle;
const osMutexAttr_t UARTMutex_attributes = {
  .name = "UARTMutex"
};
/* USER CODE BEGIN PV */
int g_ErrorCode = 0;

float tempSensor1_R1 = 10000.0f;
float tempSensor2_R1 = 10000.0f;
float tempSensor3_R1 = 10000.0f;
float tempSensor4_R1 = 10000.0f;

float tempSensor1_R2;
float tempSensor2_R2;
float tempSensor3_R2;
float tempSensor4_R2;

float tempSensor1_VoltageOut;
float tempSensor2_VoltageOut;
float tempSensor3_VoltageOut;
float tempSensor4_VoltageOut;

float tempSensor1_Kelvin;
float tempSensor2_Kelvin;
float tempSensor3_Kelvin;
float tempSensor4_Kelvin;

float tempSensor1_Farenheit;
float tempSensor2_Farenheit;
float tempSensor3_Farenheit;
float tempSensor4_Farenheit;

//ADXL345
volatile int axisSelected = AXIS_NOT_SELECTED;
int strongestAxis; //X = 0, Y = 1, Z =2
short vibrationFrame[VIBRATION_FRAME_SIZE] = {0}; //VIBRATION_FRAME_SIZE = 1024
float32_t peakFrequency = 0;
volatile float32_t vibrationRMS = 0.0f;


//CAN
CAN_TxHeaderTypeDef TxHeader;
CAN_RxHeaderTypeDef RxHeader;
uint8_t TxData[8];
uint8_t RxData[8];
uint32_t can_msg_count = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_ADC1_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_I2C1_Init(void);
static void MX_CAN1_Init(void);
void startReadSensor1(void *argument);
void startReadSesnsor2(void *argument);
void startReadSensor3(void *argument);
void startReadSensor4(void *argument);
void startBlinkLED(void *argument);
void StartDisplayStatsUART(void *argument);
void startSensorsPlausibilityCheck(void *argument);
void startSampleVibrationADXL345(void *argument);
void startFindStrongestVibrationAxisADXL345(void *argument);
void StartDisplayVibrationBufferUART(void *argument);
void startFFT_VibrationBuffer(void *argument);
void startSendMessagesCAN(void *argument);
void StartCalculateRMSVibrationFrame(void *argument);

/* USER CODE BEGIN PFP */
void Clear_ADXL345_Interrupt_With_Retry(I2C_HandleTypeDef *I2C_handle, uint32_t maxAttempts);
int Read_ADXL345_With_Retry(I2C_HandleTypeDef *I2C_handle, short *pX, short *pY, short *pZ, int maxAttempts);
int Read_Axis_ADXL345_With_Retry(I2C_HandleTypeDef *I2C_handle, int axis, short *pShort, int maxAttempts);
void Send_CAN_Message_With_Timeout(CAN_HandleTypeDef *CAN_handle, CAN_TxHeaderTypeDef *header, uint8_t *data);
void App_Error_Handler(int error_code);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
	if(GPIO_Pin == ADXL345_INT_Pin)
	{
		if (axisSelected == AXIS_IS_SELECTED) //both threads need to share the same interrupt
		{
			osThreadFlagsSet(sampleVibrationADXL345Handle, ADXL345_DATA_READY_FLAG);
		}
		else //axis not selected yet; find the strongest vibration axis
		{
			osThreadFlagsSet(findStrongestVibrationAxisADXL3Handle, ADXL345_DATA_READY_FLAG); //find the strongest axis before sampling one
		}
	}

}

void Clear_ADXL345_Interrupt_With_Retry(I2C_HandleTypeDef *I2C_handle, uint32_t maxAttempts)
{
    //clear cmsis DATA_READY flag
    osThreadFlagsClear(ADXL345_DATA_READY_FLAG);

    //attempt to clear ADXL345 hardware interrupt
    for (uint32_t attempt = 0; attempt < maxAttempts; attempt++)
    {
        if (Clear_Interrupt_ADXL345(I2C_handle) == ADXL345_CLEAR_INTERRUPT_SUCCESS)
        {
            return; //success
        }
    }

    //all attempts failed
    g_ErrorCode = ERR_ADXL345_READ_FAILED;
    Error_Handler();
}

int Read_ADXL345_With_Retry(I2C_HandleTypeDef *I2C_handle, short *pX, short *pY, short *pZ, int maxAttempts)
{
    for (int attempt = 0; attempt < maxAttempts; attempt++)
    {
        if (Read_ADXL345(I2C_handle, pX, pY, pZ) == ADXL345_READ_SUCCESS)
        {
            return attempt; //number of retries before success
        }
    }

    return maxAttempts; //all attempts failed
}

int Read_Axis_ADXL345_With_Retry(I2C_HandleTypeDef *I2C_handle, int axis, short *pShort, int maxAttempts)
{
    for (int attempt = 0; attempt < maxAttempts; attempt++)
    {
        if (Read_Axis_ADXL345(I2C_handle, axis, pShort) == ADXL345_READ_SUCCESS)
        {
            return attempt; //return number of retries before success
        }
    }

    return maxAttempts; //all attempts failed
}


void Send_CAN_Message_With_Timeout(CAN_HandleTypeDef *CAN_handle, CAN_TxHeaderTypeDef *header, uint8_t *data)
{
    uint32_t mailbox;
    uint32_t startTick = osKernelGetTickCount();

    //wait up to 100 ms for a free CAN transmit mailbox
    while (HAL_CAN_GetTxMailboxesFreeLevel(CAN_handle) == 0)
    {
        if ((osKernelGetTickCount() - startTick) >= 100U)
        {
            g_ErrorCode = ERR_HAL_CAN_TX_TIMEOUT;
            Error_Handler();
            return;
        }

        osDelay(1);
    }

    //queue the CAN message for transmission
    if (HAL_CAN_AddTxMessage(CAN_handle, header, data, &mailbox) != HAL_OK)
    {
        g_ErrorCode = ERR_HAL_CAN_TX_FAILED;
        Error_Handler();
        return;
    }
}


short find_max(const short arr[], size_t len) //TODO no error handling
{
    short max = arr[0];
    for (size_t i = 1; i < len; i++) {
        if (arr[i] > max) {
            max = arr[i];
        }
    }
    return max;
}

short find_min(const short arr[], size_t len) //TODO no error handling
{
    short min = arr[0];
    for (size_t i = 1; i < len; i++) {
        if (arr[i] < min) {
            min = arr[i];
        }
    }
    return min;
}


void App_Error_Handler(int error_code)
{
	const char *msg;
	char unknown_msg[64];

	uint32_t mb0;

	switch (error_code)
	{
		case ERR_ADXL345_INIT_FAILED:
			msg = "ERROR 3: ADXL345 initialization failed\r\n";
			break;

		case ERR_ADXL345_READ_FAILED:
			msg = "ERROR 4: ADXL345 read failed\r\n";
			break;

		case ERR_ADXL345_CONFIGURE_INTERRUPT_FAILED:
			msg = "ERROR 5: ADXL345 interrupt configuration failed\r\n";
			break;

		case ERR_TEMP_SENSOR_PLAUSIBILITY_CHECK_FAILED:
			msg = "ERROR 7: Temperature sensor plausibility check failed\r\n";
			break;

		case ERR_RFFT_INIT_FAILED:
			msg = "ERROR 12: RFFT initialization failed\r\n";
			break;

		case ERR_FFT_THREAD_FLAGS_WAIT_FAILED:
			msg = "ERROR 13: FFT thread flags wait failed\r\n";
			break;

		case ERR_RMS_THREAD_FLAGS_WAIT_FAILED:
		    msg = "ERROR 14: RMS thread flags wait failed\r\n";
		    break;

		case ERR_HAL_I2C_INIT_FAILED:
			msg = "ERROR 20: HAL I2C initialization failed\r\n";
			break;

		case ERR_HAL_ADC_INIT_FAILED:
			msg = "ERROR 30: HAL ADC initialization failed\r\n";
			break;

		case ERR_HAL_ADC_CONFIG_CHANNEL_FAILED:
			msg = "ERROR 31: HAL ADC channel configuration failed\r\n";
			break;

		case ERR_HAL_UART_INIT_FAILED:
			msg = "ERROR 40: HAL UART initialization failed\r\n";
			break;

		case ERR_HAL_RCC_OSC_CONFIG_FAILED:
			msg = "ERROR 51: RCC oscillator configuration failed\r\n";
			break;

		case ERR_HAL_RCC_CLOCK_CONFIG_FAILED:
			msg = "ERROR 52: RCC clock configuration failed\r\n";
			break;

		case ERR_HAL_CAN_START_FAILED:
		    msg = "ERROR 60: CAN startup failed\r\n";
		    break;

		case ERR_HAL_CAN_CONFIG_FAILED:
		    msg = "ERROR 61: CAN filter configuration failed\r\n";
		    break;

		case ERR_HAL_CAN_TX_TIMEOUT:
		    msg = "ERROR 62: CAN transmit mailbox timeout\r\n";
		    break;

		case ERR_HAL_CAN_TX_FAILED:
		    msg = "ERROR 63: CAN message enqueue failed\r\n";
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

	if(hcan1.Instance == CAN1 && hcan1.State == HAL_CAN_STATE_LISTENING && HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) > 0)
	{
	    TxHeader.DLC = 4;
	    TxHeader.IDE = CAN_ID_STD;
	    TxHeader.RTR = CAN_RTR_DATA;
	    TxHeader.StdId = CAN_ID_ERR_CODE;

		memcpy(TxData, &error_code, sizeof(error_code));

		if (HAL_CAN_AddTxMessage(&hcan1, &TxHeader, TxData, &mb0) == HAL_OK)
		{
			uint32_t startTick = HAL_GetTick();

			while (HAL_CAN_IsTxMessagePending(&hcan1, mb0)) //THIS IS ASYNCHRONOUS MAKE SURE ITS SENT OUT OR AT LEAST TIME OUT EXPIRES TO RESET THE ENTIRE MCU
			{
				if ((HAL_GetTick() - startTick) >= 100U)
				{
					break;
				}
			}
		}
	}

	NVIC_SystemReset(); //RESET THE MCU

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
  MX_ADC1_Init();
  MX_USART2_UART_Init();
  MX_I2C1_Init();
  MX_CAN1_Init();
  /* USER CODE BEGIN 2 */

  CAN_FilterTypeDef filter = {0}; //CAN FILTER INIT

  filter.FilterActivation     = ENABLE;
  filter.FilterBank            = 0;
  filter.SlaveStartFilterBank  = 14;
  filter.FilterFIFOAssignment  = CAN_FILTER_FIFO0;
  filter.FilterMode            = CAN_FILTERMODE_IDMASK;
  filter.FilterScale           = CAN_FILTERSCALE_32BIT;

  filter.FilterIdHigh          = 0;
  filter.FilterIdLow           = 0;
  filter.FilterMaskIdHigh      = 0;
  filter.FilterMaskIdLow       = 0;

  if(HAL_CAN_ConfigFilter(&hcan1, &filter) != HAL_OK)
  {
	  g_ErrorCode = ERR_HAL_CAN_CONFIG_FAILED;
	  Error_Handler();
  }

  if(HAL_CAN_Start(&hcan1) != HAL_OK)
  {
	  g_ErrorCode = ERR_HAL_CAN_START_FAILED;
	  Error_Handler();
  }

  if(Init_ADXL345(&hi2c1, &huart2) != 1) //Init adxl345
  {
	  g_ErrorCode = ERR_ADXL345_INIT_FAILED;
	  Error_Handler();
  }
  /* USER CODE END 2 */

  /* Init scheduler */
  osKernelInitialize();
  /* Create the mutex(es) */
  /* creation of ADC1Mutex */
  ADC1MutexHandle = osMutexNew(&ADC1Mutex_attributes);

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
  /* creation of readSensor1 */
  readSensor1Handle = osThreadNew(startReadSensor1, NULL, &readSensor1_attributes);

  /* creation of readSensor2 */
  readSensor2Handle = osThreadNew(startReadSesnsor2, NULL, &readSensor2_attributes);

  /* creation of readSensor3 */
  readSensor3Handle = osThreadNew(startReadSensor3, NULL, &readSensor3_attributes);

  /* creation of readSensor4 */
  readSensor4Handle = osThreadNew(startReadSensor4, NULL, &readSensor4_attributes);

  /* creation of blinkLED */
  blinkLEDHandle = osThreadNew(startBlinkLED, NULL, &blinkLED_attributes);

  /* creation of displayStatsUART */
  displayStatsUARTHandle = osThreadNew(StartDisplayStatsUART, NULL, &displayStatsUART_attributes);

  /* creation of sensorsPlausibilityCheck */
  sensorsPlausibilityCheckHandle = osThreadNew(startSensorsPlausibilityCheck, NULL, &sensorsPlausibilityCheck_attributes);

  /* creation of sampleVibrationADXL345 */
  sampleVibrationADXL345Handle = osThreadNew(startSampleVibrationADXL345, NULL, &sampleVibrationADXL345_attributes);

  /* creation of findStrongestVibrationAxisADXL3 */
  findStrongestVibrationAxisADXL3Handle = osThreadNew(startFindStrongestVibrationAxisADXL345, NULL, &findStrongestVibrationAxisADXL3_attributes);

  /* creation of displayVibrationBufferUART */
  displayVibrationBufferUARTHandle = osThreadNew(StartDisplayVibrationBufferUART, NULL, &displayVibrationBufferUART_attributes);

  /* creation of FFT_VibrationBuffer */
  FFT_VibrationBufferHandle = osThreadNew(startFFT_VibrationBuffer, NULL, &FFT_VibrationBuffer_attributes);

  /* creation of sendMessagesCAN */
  sendMessagesCANHandle = osThreadNew(startSendMessagesCAN, NULL, &sendMessagesCAN_attributes);

  /* creation of calculateRMSVibrationFrame */
  calculateRMSVibrationFrameHandle = osThreadNew(StartCalculateRMSVibrationFrame, NULL, &calculateRMSVibrationFrame_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

  /* Initialize leds */
  BSP_LED_Init(LED2);

  /* Initialize USER push-button, will be used to trigger an interrupt each time it's pressed.*/
  BSP_PB_Init(BUTTON_USER, BUTTON_MODE_EXTI);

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
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV2;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_0;
  sConfig.Rank = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_3CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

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
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 400000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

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

  /*Configure GPIO pin : ADXL345_INT_Pin */
  GPIO_InitStruct.Pin = ADXL345_INT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  HAL_GPIO_Init(ADXL345_INT_GPIO_Port, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI3_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(EXTI3_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

float Read_ADC_Voltage(ADC_HandleTypeDef *hadc, int ADC_CHANNEL) {

	ADC_ChannelConfTypeDef sConfig = {0};
	sConfig.Rank = 1;
	sConfig.SamplingTime = ADC_SAMPLETIME_84CYCLES;

	switch(ADC_CHANNEL)
	{
	 case 0:
	  sConfig.Channel = ADC_CHANNEL_0;
	  break;
	 case 1:
	  sConfig.Channel = ADC_CHANNEL_1;
	  break;
	 case 4:
	  sConfig.Channel = ADC_CHANNEL_4;
	  break;
	 case 6:
	  sConfig.Channel = ADC_CHANNEL_6;
	  break;
	 default:
	  sConfig.Channel = ADC_CHANNEL_0;
	  break;
	}

	if (HAL_ADC_ConfigChannel(hadc, &sConfig) != HAL_OK) //TODO add attempts here?
	{
		g_ErrorCode = ERR_HAL_ADC_CONFIG_CHANNEL_FAILED;
		Error_Handler();
	}

	uint32_t raw_value = 0;
    float voltage = 0.0f;

    //start ADC conversion
    HAL_ADC_Start(hadc);

    //wait for conversion to finish (timeout of 10 ms)
    if (HAL_ADC_PollForConversion(hadc, 10) == HAL_OK) {
        //read raw digital value (0 to 4095 for 12-bit value)
        raw_value = HAL_ADC_GetValue(hadc);

        //Convert raw value to voltage 3.3v 12bit adc
        voltage = ((float)raw_value / 4095.0f) * 3.3f;
    }

    //Stop the ADC (optional in single-conversion mode, good practice)
    HAL_ADC_Stop(hadc);

    return voltage;
}


/* USER CODE END 4 */

/* USER CODE BEGIN Header_startReadSensor1 */
/**
  * @brief  Function implementing the readSensor1 thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_startReadSensor1 */
void startReadSensor1(void *argument)
{
  /* USER CODE BEGIN 5 */
	/* Infinite loop */
	for(;;)
	{
		//read sensor, solve for resistance based on voltage divider equation solving for r2
		float voltageIn = 3.3f;
		osMutexAcquire(ADC1MutexHandle, osWaitForever); //acquire ADC1 mutex
		tempSensor1_VoltageOut = Read_ADC_Voltage(&hadc1, ADC_CHANNEL_0);
		osMutexRelease(ADC1MutexHandle); //release the ADC1 mutex

		tempSensor1_R2 = tempSensor1_R1 * (tempSensor1_VoltageOut / (voltageIn - tempSensor1_VoltageOut));

		//calculate temperature from resistance (beta equation)
		tempSensor1_Kelvin = 1.0f / (1.0f/298.15f + 1.0f/3435.0f * logf(tempSensor1_R2/tempSensor1_R1));
		tempSensor1_Farenheit = (tempSensor1_Kelvin - 273.15f) * 9.0f / 5.0f + 32.0f;

		osDelay(1000);
	}
  /* USER CODE END 5 */
}

/* USER CODE BEGIN Header_startReadSesnsor2 */
/**
* @brief Function implementing the readSensor2 thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_startReadSesnsor2 */
void startReadSesnsor2(void *argument)
{
  /* USER CODE BEGIN startReadSesnsor2 */
	  /* Infinite loop */
	  for(;;)
	  {
		//read sensor, solve for resistance based on voltage divider equation solving for r2
		float voltageIn = 3.3f;
		osMutexAcquire(ADC1MutexHandle, osWaitForever); //acquire ADC1 mutex
		tempSensor2_VoltageOut = Read_ADC_Voltage(&hadc1, ADC_CHANNEL_1); //PA1 ADC
		osMutexRelease(ADC1MutexHandle); //release the ADC1 mutex

		tempSensor2_R2 = tempSensor2_R1 * (tempSensor2_VoltageOut / (voltageIn - tempSensor2_VoltageOut));

		//calculate temperature from resistance (beta equation)
		tempSensor2_Kelvin = 1.0f / (1.0f/298.15f + 1.0f/3435.0f * logf(tempSensor2_R2/tempSensor2_R1));
		tempSensor2_Farenheit = (tempSensor2_Kelvin - 273.15f) * 9.0f / 5.0f + 32.0f;

		osDelay(1000); //wait 1 second in between readings to allow other tasks to run
	  }
  /* USER CODE END startReadSesnsor2 */
}

/* USER CODE BEGIN Header_startReadSensor3 */
/**
* @brief Function implementing the readSensor3 thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_startReadSensor3 */
void startReadSensor3(void *argument)
{
  /* USER CODE BEGIN startReadSensor3 */
  /* Infinite loop */
  for(;;)
  {
	//read sensor, solve for resistance based on voltage divider equation solving for r2
	float voltageIn = 3.3f;
	osMutexAcquire(ADC1MutexHandle, osWaitForever); //acquire ADC1 mutex
	tempSensor3_VoltageOut = Read_ADC_Voltage(&hadc1, 4); //PA4 ADC
	osMutexRelease(ADC1MutexHandle); //release the ADC1 mutex

	tempSensor3_R2 = tempSensor3_R1 * (tempSensor3_VoltageOut / (voltageIn - tempSensor3_VoltageOut));

	//calculate temperature from resistance (beta equation)
	tempSensor3_Kelvin = 1.0f / (1.0f/298.15f + 1.0f/3435.0f * logf(tempSensor3_R2/tempSensor3_R1));
	tempSensor3_Farenheit = (tempSensor3_Kelvin - 273.15f) * 9.0f / 5.0f + 32.0f;

	osDelay(1000); //wait 1 second in between readings to allow other tasks to run
  }
  /* USER CODE END startReadSensor3 */
}

/* USER CODE BEGIN Header_startReadSensor4 */
/**
* @brief Function implementing the readSensor4 thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_startReadSensor4 */
void startReadSensor4(void *argument)
{
  /* USER CODE BEGIN startReadSensor4 */
  /* Infinite loop */
  for(;;)
  {
	//read sensor, solve for resistance based on voltage divider equation solving for r2
	float voltageIn = 3.3f;
	osMutexAcquire(ADC1MutexHandle, osWaitForever); //acquire ADC1 mutex
	tempSensor4_VoltageOut = Read_ADC_Voltage(&hadc1, ADC_CHANNEL_6); //PA6 ADC
	osMutexRelease(ADC1MutexHandle); //release the ADC1 mutex
	//float r1 = 10000.0f;

	tempSensor4_R2 = tempSensor4_R1 * (tempSensor4_VoltageOut / (voltageIn - tempSensor4_VoltageOut));


	//calculate temperature from resistance (beta equation)
	tempSensor4_Kelvin = 1.0f / (1.0f/298.15f + 1.0f/3435.0f * logf(tempSensor4_R2/tempSensor4_R1));
	tempSensor4_Farenheit = (tempSensor4_Kelvin - 273.15f) * 9.0f / 5.0f + 32.0f;

	osDelay(1000); //wait 1 second in between readings to allow other tasks to run
  }
  /* USER CODE END startReadSensor4 */
}

/* USER CODE BEGIN Header_startBlinkLED */
/**
* @brief Function implementing the blinkLED thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_startBlinkLED */
void startBlinkLED(void *argument)
{
  /* USER CODE BEGIN startBlinkLED */
  /* Infinite loop */
  for(;;)
  {
	HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_SET);
	osDelay(2000);
	HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);
	osDelay(2000);
  }
  /* USER CODE END startBlinkLED */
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
	//osThreadSuspend(osThreadGetId());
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

	  snprintf(msg, sizeof(msg), "Strongest vibration frequency: %.2f Hz\r\n", peakFrequency);
	  HAL_UART_Transmit(&huart2, (uint8_t *)msg, strlen(msg), 1000);

	  //check stack usage
	  uint32_t freeStack = osThreadGetStackSpace(osThreadGetId());
	  snprintf(msg, sizeof(msg), "Minimum free stack: %lu bytes\r\n", (unsigned long)freeStack);
	  HAL_UART_Transmit(&huart2, (uint8_t *)msg, strlen(msg), 100);


	  osMutexRelease(UARTMutexHandle);

	  osDelay(5000); //wait every 5 seconds
  }
  /* USER CODE END StartDisplayStatsUART */
}

/* USER CODE BEGIN Header_startSensorsPlausibilityCheck */
/**
* @brief Function implementing the sensorsPlausibilityCheck thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_startSensorsPlausibilityCheck */
void startSensorsPlausibilityCheck(void *argument)
{
  /* USER CODE BEGIN startSensorsPlausibilityCheck */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END startSensorsPlausibilityCheck */
}

/* USER CODE BEGIN Header_startSampleVibrationADXL345 */
/**
* @brief Function implementing the sampleVibrationADXL345 thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_startSampleVibrationADXL345 */
void startSampleVibrationADXL345(void *argument)
{
  /* USER CODE BEGIN startSampleVibrationADXL345 */
  osThreadFlagsWait(AXIS_SELECTED_FLAG, osFlagsWaitAny, osWaitForever); //this waits for the AXIS_SELECTED_FLAG aka findStrongestVibrationAxis task must complete once before this task can run
  uint32_t lastAxisSelectionTick = osKernelGetTickCount();
  /* Infinite loop */
  for(;;)
  {
	int cnt = 0;
	int frame_valid = 1;

	Clear_ADXL345_Interrupt_With_Retry(&hi2c1, ADXL345_MAX_READ_ATTEMPTS); //clears DATA_READY flag and attempts to clear ADXL345 hardware interrupt 3 times

	while(cnt < VIBRATION_FRAME_SIZE) //while count is less than 1024 VIBRATION_FRAME_SIZE
	{
		osThreadFlagsWait(ADXL345_DATA_READY_FLAG, osFlagsWaitAny, osWaitForever); //wait for the data ready flag between each sample

		//read each short into the frame with retries
		int attempt = Read_Axis_ADXL345_With_Retry(&hi2c1, strongestAxis, &vibrationFrame[cnt], ADXL345_MAX_READ_ATTEMPTS);

		if (attempt == ADXL345_MAX_READ_ATTEMPTS)
		{
		    g_ErrorCode = ERR_ADXL345_READ_FAILED; //if there were 3 attempts its likely communication with the ADXL345 is broken
		    Error_Handler();
		}

		if (attempt > 0) //if there were multiple attempts it's likely the frame is not sampled cleanly
		{
		    frame_valid = 0; //declare the frame invalid
		}

		cnt++; //increment the count
	}

	//if the frame is valid signal the FFTtask and RMStask that we're finished populating the frame
	if (frame_valid)
	{
	    osThreadFlagsSet(FFT_VibrationBufferHandle, FFT_FRAME_READY_FLAG);
	    osThreadFlagsSet(calculateRMSVibrationFrameHandle, RMS_FRAME_READY_FLAG); //signal RMS task ready
	    osThreadFlagsSet(displayVibrationBufferUARTHandle, 0x01); //this task isn't really used anymore but signal it anyway
	}

	osDelay(10000); //wait around 10 seconds between capturing vibrationFrames

	if ((osKernelGetTickCount() - lastAxisSelectionTick) >= 60000U) //signal the findStrongestVibrationAxis task to find and select the new strongest axis every 60 seconds
	{
	    axisSelected = AXIS_NOT_SELECTED;
	    osThreadFlagsSet(findStrongestVibrationAxisADXL3Handle, AXIS_RESELECT_REQUEST_FLAG); //signal the findStrongestVibrationAxis task
	    osThreadFlagsWait(AXIS_SELECTED_FLAG, osFlagsWaitAny, osWaitForever); //this is where we wait for findStrongestVibrationAxis task to signal AXIS_SELECTED_FLAG at a safe point between sampling frames when findStrongestVibrationAxis is running this task will be sitting right here until it is done.
	    lastAxisSelectionTick = osKernelGetTickCount();
	}
  }
  /* USER CODE END startSampleVibrationADXL345 */
}

/* USER CODE BEGIN Header_startFindStrongestVibrationAxisADXL345 */
/**
* @brief Function implementing the findStrongestVibrationAxisADXL3 thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_startFindStrongestVibrationAxisADXL345 */
void startFindStrongestVibrationAxisADXL345(void *argument)
{
  /* USER CODE BEGIN startFindStrongestVibrationAxisADXL345 */
  if (Configure_Interrupt_ADXL345(&hi2c1) != 1) //configure once at startup
  {
	 g_ErrorCode = ERR_ADXL345_CONFIGURE_INTERRUPT_FAILED;
	 Error_Handler();
  }

  /* Infinite loop */
  for(;;)
  {
	axisSelected = AXIS_NOT_SELECTED;
	short x_buf[256];
	short y_buf[256];
	short z_buf[256];

	//it's a good idea to clear the hardware interrupt before taking the 256 samples
	Clear_ADXL345_Interrupt_With_Retry(&hi2c1, ADXL345_MAX_READ_ATTEMPTS); //clears ADXL345_DATA_READY flag and attempts to clear ADXL345 hardware interrupt 3 times

	int cnt = 0;

	while(cnt < 256)
	{
		short x = 0, y = 0, z = 0;

		osThreadFlagsWait(ADXL345_DATA_READY_FLAG, osFlagsWaitAny, osWaitForever);

		int attempt = Read_ADXL345_With_Retry(&hi2c1, &x, &y, &z, ADXL345_MAX_READ_ATTEMPTS); //attempt to read each sample max of with a max attempt of 3 times for security

		if (attempt == ADXL345_MAX_READ_ATTEMPTS)
		{
		    g_ErrorCode = ERR_ADXL345_READ_FAILED;
		    Error_Handler();
		}

		x_buf[cnt] = x;
		y_buf[cnt] = y;
		z_buf[cnt] = z;

		cnt++;
	}

	short max_x = find_max(x_buf, sizeof(x_buf) / sizeof(x_buf[0]));
	short max_y = find_max(y_buf, sizeof(y_buf) / sizeof(y_buf[0]));
	short max_z = find_max(z_buf, sizeof(z_buf) / sizeof(z_buf[0]));

	short min_x = find_min(x_buf, sizeof(x_buf) / sizeof(x_buf[0]));
	short min_y = find_min(y_buf, sizeof(y_buf) / sizeof(y_buf[0]));
	short min_z = find_min(z_buf, sizeof(z_buf) / sizeof(z_buf[0]));

	int32_t x_strength = max_x - min_x; //use int32_t to prevent potential 16bit overflows
	int32_t y_strength = max_y - min_y;
	int32_t z_strength = max_z - min_z;

	if(x_strength >= y_strength && x_strength >= z_strength) strongestAxis = ADXL345_X_AXIS;
	else if(y_strength >= z_strength) strongestAxis = ADXL345_Y_AXIS;
	else strongestAxis = ADXL345_Z_AXIS;


	axisSelected = AXIS_IS_SELECTED;
	osThreadFlagsSet(sampleVibrationADXL345Handle, AXIS_SELECTED_FLAG);
	osThreadFlagsWait(AXIS_RESELECT_REQUEST_FLAG, osFlagsWaitAny, osWaitForever); //wait for sampling task to request axis reselection
  }
  /* USER CODE END startFindStrongestVibrationAxisADXL345 */
}

/* USER CODE BEGIN Header_StartDisplayVibrationBufferUART */
/**
* @brief Function implementing the displayVibrationBufferUART thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartDisplayVibrationBufferUART */
void StartDisplayVibrationBufferUART(void *argument)
{
  /* USER CODE BEGIN StartDisplayVibrationBufferUART */
  osThreadSuspend(osThreadGetId()); //TODO DISABLED THIS TASK

  osThreadFlagsWait(0x01, osFlagsWaitAny, osWaitForever); //wait for signal from the startSampleVibrationADXL345 task
  /* Infinite loop */
  for(;;)
  {
    char msg[32];

    osMutexAcquire(UARTMutexHandle, osWaitForever); //acquire the uart mutex

    for(int i = 0; i < sizeof(vibrationFrame) / sizeof(vibrationFrame[0]); i++)
    {
      snprintf(msg, sizeof(msg), "%d\r\n", vibrationFrame[i]);
      HAL_UART_Transmit(&huart2, (uint8_t *)msg, strlen(msg), 100);
    }

    osMutexRelease(UARTMutexHandle);
    osThreadExit();
  }
  /* USER CODE END StartDisplayVibrationBufferUART */
}

/* USER CODE BEGIN Header_startFFT_VibrationBuffer */
/**
* @brief Function implementing the FFT_VibrationBuffer thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_startFFT_VibrationBuffer */
void startFFT_VibrationBuffer(void *argument)
{
  /* USER CODE BEGIN startFFT_VibrationBuffer */
  // Static so these large arrays don't consume task stack
  static float32_t fftInput[VIBRATION_FRAME_SIZE];
  static float32_t fftOutput[VIBRATION_FRAME_SIZE];

  arm_rfft_fast_instance_f32 fft;

  for (;;)
  {

	  // Wait until all 1024 samples are collected
	  uint32_t flags = osThreadFlagsWait(FFT_FRAME_READY_FLAG, osFlagsWaitAny, osWaitForever );

	  if (flags & osFlagsError)
	  {
		  g_ErrorCode = ERR_FFT_THREAD_FLAGS_WAIT_FAILED;
		  Error_Handler();
	  }

	  // Initialize 1024-point real FFT
	  if (arm_rfft_fast_init_f32(&fft, VIBRATION_FRAME_SIZE) != ARM_MATH_SUCCESS)
	  {
		  g_ErrorCode = ERR_RFFT_INIT_FAILED;
		  Error_Handler();
	  }

	  // Calculate mean to remove gravity/DC offset
	  float32_t mean = 0.0f;

	  for (uint32_t i = 0; i < VIBRATION_FRAME_SIZE; i++)
	  {
		  mean += (float32_t)vibrationFrame[i];
	  }

	  mean /= VIBRATION_FRAME_SIZE;

	  // Remove DC offset and apply Hann window
	  for (uint32_t i = 0; i < VIBRATION_FRAME_SIZE; i++)
	  {
		  float32_t window = 0.5f - 0.5f * cosf((2.0f * FFT_PI * i) / (VIBRATION_FRAME_SIZE - 1U));

		  fftInput[i] = ((float32_t)vibrationFrame[i] - mean) * window;
	  }

	  // Forward real FFT
	  arm_rfft_fast_f32(&fft, fftInput, fftOutput, 0);

	  // Find strongest frequency bin, excluding DC
	  uint32_t peakBin = 1;
	  float32_t peakPower = 0.0f;

	  for (uint32_t k = 1; k < VIBRATION_FRAME_SIZE / 2; k++)
	  {
		  float32_t real = fftOutput[2U * k];
		  float32_t imag = fftOutput[2U * k + 1U];

		  float32_t power = real * real + imag * imag;

		  if (power > peakPower)
		  {
			  peakPower = power;
			  peakBin = k;
		  }
	  }

	  // Convert FFT bin to Hz
	  peakFrequency = ((float32_t)peakBin * SAMPLE_RATE_HZ) / VIBRATION_FRAME_SIZE;

  }

  /* USER CODE END startFFT_VibrationBuffer */
}

/* USER CODE BEGIN Header_startSendMessagesCAN */
/**
* @brief Function implementing the sendMessagesCAN thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_startSendMessagesCAN */
void startSendMessagesCAN(void *argument)
{
  /* USER CODE BEGIN startSendMessagesCAN */
	uint8_t TxData[8];
	CAN_TxHeaderTypeDef TxHeader = {0};

	TxHeader.DLC = 4;
	TxHeader.IDE = CAN_ID_STD;
	TxHeader.RTR = CAN_RTR_DATA;

	/* Infinite loop */
	for (;;)
	{
		//NodeA heartbeat with uptime message
		TxHeader.StdId = CAN_ID_NODEA_HEARTBEAT;
		uint32_t uptime = osKernelGetTickCount();
		memcpy(TxData, &uptime, sizeof(uptime));
		Send_CAN_Message_With_Timeout(&hcan1, &TxHeader, TxData);

		//Sensor1 farenheit message
		TxHeader.StdId = CAN_ID_SENSOR1_FARENHEIT;
		memcpy(TxData, &tempSensor1_Farenheit, sizeof(tempSensor1_Farenheit));
		Send_CAN_Message_With_Timeout(&hcan1, &TxHeader, TxData);
		//Sensor2 farenheit message
		TxHeader.StdId = CAN_ID_SENSOR2_FARENHEIT;
		memcpy(TxData, &tempSensor2_Farenheit, sizeof(tempSensor2_Farenheit));
		Send_CAN_Message_With_Timeout(&hcan1, &TxHeader, TxData);
		//Sensor3 farenheit message
		TxHeader.StdId = CAN_ID_SENSOR3_FARENHEIT;
		memcpy(TxData, &tempSensor3_Farenheit, sizeof(tempSensor3_Farenheit));
		Send_CAN_Message_With_Timeout(&hcan1, &TxHeader, TxData);
		//Sensor4 farenheit message
		TxHeader.StdId = CAN_ID_SENSOR4_FARENHEIT;
		memcpy(TxData, &tempSensor4_Farenheit, sizeof(tempSensor4_Farenheit));
		Send_CAN_Message_With_Timeout(&hcan1, &TxHeader, TxData);


		//Sensor1 voltage message
		TxHeader.StdId = CAN_ID_SENSOR1_VOLTAGE;
		memcpy(TxData, &tempSensor1_VoltageOut, sizeof(tempSensor1_VoltageOut));
		Send_CAN_Message_With_Timeout(&hcan1, &TxHeader, TxData);
		//Sensor2 voltage message
		TxHeader.StdId = CAN_ID_SENSOR2_VOLTAGE;
		memcpy(TxData, &tempSensor2_VoltageOut, sizeof(tempSensor2_VoltageOut));
		Send_CAN_Message_With_Timeout(&hcan1, &TxHeader, TxData);
		//Sensor3 voltage message
		TxHeader.StdId = CAN_ID_SENSOR3_VOLTAGE;
		memcpy(TxData, &tempSensor3_VoltageOut, sizeof(tempSensor3_VoltageOut));
		Send_CAN_Message_With_Timeout(&hcan1, &TxHeader, TxData);
		//Sensor4 voltage message
		TxHeader.StdId = CAN_ID_SENSOR4_VOLTAGE;
		memcpy(TxData, &tempSensor4_VoltageOut, sizeof(tempSensor4_VoltageOut));
		Send_CAN_Message_With_Timeout(&hcan1, &TxHeader, TxData);


		//Sensor1 R2 message
		TxHeader.StdId = CAN_ID_SENSOR1_R2;
		memcpy(TxData, &tempSensor1_R2, sizeof(tempSensor1_R2));
		Send_CAN_Message_With_Timeout(&hcan1, &TxHeader, TxData);
		//Sensor2 R2 message
		TxHeader.StdId = CAN_ID_SENSOR2_R2;
		memcpy(TxData, &tempSensor2_R2, sizeof(tempSensor2_R2));
		Send_CAN_Message_With_Timeout(&hcan1, &TxHeader, TxData);
		//Sensor3 R2 message
		TxHeader.StdId = CAN_ID_SENSOR3_R2;
		memcpy(TxData, &tempSensor3_R2, sizeof(tempSensor3_R2));
		Send_CAN_Message_With_Timeout(&hcan1, &TxHeader, TxData);
		//Sensor4 R2 message
		TxHeader.StdId = CAN_ID_SENSOR4_R2;
		memcpy(TxData, &tempSensor4_R2, sizeof(tempSensor4_R2));
		Send_CAN_Message_With_Timeout(&hcan1, &TxHeader, TxData);


		//Strongest vibration frequency message
		TxHeader.StdId = CAN_ID_STRONGEST_VIBRATION_FREQUENCY;
		memcpy(TxData, &peakFrequency, sizeof(peakFrequency));
		Send_CAN_Message_With_Timeout(&hcan1, &TxHeader, TxData);


		//Vibration RMS message
		TxHeader.StdId = CAN_ID_VIBRATION_RMS;
		float32_t rmsToSend = vibrationRMS;
		memcpy(TxData, &rmsToSend, sizeof(rmsToSend));
		Send_CAN_Message_With_Timeout(&hcan1, &TxHeader, TxData);


		osDelay(1000);
	}

  /* USER CODE END startSendMessagesCAN */
}

/* USER CODE BEGIN Header_StartCalculateRMSVibrationFrame */
/**
* @brief Function implementing the calculateRMSVibrationFrame thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartCalculateRMSVibrationFrame */
void StartCalculateRMSVibrationFrame(void *argument)
{
  /* USER CODE BEGIN StartCalculateRMSVibrationFrame */
	static float32_t rmsInput[VIBRATION_FRAME_SIZE];
	float32_t mean;

	/* Infinite loop */
	for (;;)
	{
		//wait for sampling task to finish collecting 1024 samples
		uint32_t flags = osThreadFlagsWait(RMS_FRAME_READY_FLAG, osFlagsWaitAny, osWaitForever);

		if (flags & osFlagsError)
		{
			g_ErrorCode = ERR_RMS_THREAD_FLAGS_WAIT_FAILED;
			Error_Handler();
		}

		//convert signed 16-bit samples to floats
		for (uint32_t i = 0; i < VIBRATION_FRAME_SIZE; i++)
		{
			rmsInput[i] = (float32_t)vibrationFrame[i];
		}

		//calculate average acceleration
		arm_mean_f32(rmsInput, VIBRATION_FRAME_SIZE, &mean);

		//remove gravity/DC offset
		arm_offset_f32(rmsInput, -mean, rmsInput, VIBRATION_FRAME_SIZE);

		//calculate RMS vibration
		float32_t rms;
		arm_rms_f32(rmsInput, VIBRATION_FRAME_SIZE, &rms);
		vibrationRMS = rms;
	}
  /* USER CODE END StartCalculateRMSVibrationFrame */
}

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM6 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM6)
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
	App_Error_Handler(g_ErrorCode);

	// Halt after attempting to report the error.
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
