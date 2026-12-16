/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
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
#include <math.h>
#include "cmsis_os.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "lis3dsh.h"
#include "vibration.h"
#include "temperature.h"
#include "ntc.h"
#include "machine_health.h"
#include "app_config.h"
// #include "bsp_gpio.h"
// #include "bsp_spi.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/* USER CODE BEGIN PV */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
SPI_HandleTypeDef hspi1;
// UART_HandleTypeDef huart2;
ADC_HandleTypeDef hadc1;
AccelSampleVal_t accel_samples[VIBRATION_BUFFER_COUNT][NUM_SAMPLES];
VibrationStatus_t vibration_status;
TemperatureStatus_t temperature_status;
MachineStatus_t machine_status;

uint8_t status_reg_value = 0;
uint8_t acquisition_error = 0;
uint8_t capture_complete = 0;
uint32_t capture_count = 0;
uint32_t wait_start_tick = 0;
uint32_t sample_count = 0;

uint32_t acquisition_start_tick = 0;
uint32_t processing_start_tick = 0;
uint32_t temperature_start_tick = 0;
volatile uint32_t acquisition_time_ms = 0;
volatile uint32_t processing_time_ms = 0;
volatile uint32_t temperature_processing_time_ms = 0;

TaskHandle_t temperatureTaskHandle = NULL;
TaskHandle_t vibrationAcqTaskHandle = NULL;
TaskHandle_t vibrationProcTaskHandle = NULL;

QueueHandle_t free_sample_Buffer = NULL;
QueueHandle_t ready_sample_Buffer = NULL;


/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_SPI1_Init(void);
// static void MX_USART2_UART_Init(void);
static void MX_ADC1_Init(void);
void StartDefaultTask(void *argument);
void TemperatureTask(void *arg);
void VibrationAcqTask(void *arg);
void VibrationProcTask(void *arg);

/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void TemperatureTask(void *arg)
{
	TickType_t lastWakeTime = xTaskGetTickCount();    // schedule the next execution based on fixed time

	while(1)
	{
		temperature_start_tick = HAL_GetTick();
		// Read NTC thermistor ADC value
		NTC_ReadADC();
		// Calculate NTC resistance
		NTC_CalculateResistance();
		// Calculate temperature
		NTC_CalculateTemperature();
		// Temperature classification
		temperature_status = Temperature_Classify(ntc_temperature_celsius);

		temperature_processing_time_ms = HAL_GetTick() - temperature_start_tick;

		vTaskDelayUntil(&lastWakeTime, pdMS_TO_TICKS(1000));
	}
}


void VibrationAcqTask(void *arg)
{
	uint8_t acq_buffer_index;
	while(1)
	{
	  if(xQueueReceive(free_sample_Buffer, &acq_buffer_index, portMAX_DELAY) == pdPASS)
	  {
		  // Reset acquisition variables
		  sample_count = 0;
		  acquisition_error = 0;
		  capture_complete = 0;
		  acquisition_start_tick = HAL_GetTick();
		  // Acquire 400 accelerometer samples
		  while (sample_count < NUM_SAMPLES)
		  {
			  status_reg_value = 0;
			  wait_start_tick = HAL_GetTick();

			  // Wait until new XYZ data is available
			  while ((status_reg_value & LIS3DSH_ZYXDA) == 0)
			  {
				  status_reg_value = LIS3DSH_ReadRegister(LIS3DSH_STATUS_REG);
				  // Check data ready timeout
				  if ((HAL_GetTick() - wait_start_tick) >= LIS3DSH_DATA_READY_TIMEOUT)
				  {
					  acquisition_error = 1;
					  break;
				  }
			  }

			  if (acquisition_error != 0)
			  {
				  break;
			  }

			  // Read and store XYZ sample in aquired buffer
			  LIS3DSH_ReadXYZ(&accel_samples[acq_buffer_index][sample_count]);
			  sample_count++;
		  }

		  acquisition_time_ms = HAL_GetTick() - acquisition_start_tick;

		  // Process only after successful acquisition
		  if ((acquisition_error == 0) && (sample_count == NUM_SAMPLES))
		  {
			  capture_complete = 1;
			  capture_count++;

              // Transfer ownership to processing task
              if (xQueueSend(ready_sample_Buffer, &acq_buffer_index, 0) != pdPASS)
              {
                  Error_Handler();
              }
		  }
		  else
		  {
	         // Return incomplete buffer to free queue
			 if (xQueueSend(free_sample_Buffer, &acq_buffer_index, 0) != pdPASS)
			 {
				Error_Handler();
			 }
		  }
		  vTaskDelay(pdMS_TO_TICKS(100));
	   }
	}
}

void VibrationProcTask(void *arg)
{
	uint8_t proc_buffer_index;
	while(1)
	{
		if(xQueueReceive(ready_sample_Buffer, &proc_buffer_index, portMAX_DELAY) == pdPASS)
		{
			if(proc_buffer_index >= VIBRATION_BUFFER_COUNT)
			{
				Error_Handler();
			}

			processing_start_tick = HAL_GetTick();
			rms_3d_g = Vibration_CalculateRMS(accel_samples[proc_buffer_index]);

			// Classify vibration
			if (rms_3d_g >= 0.0f)
			{
				vibration_status = Vibration_Classify(rms_3d_g);
			}
			processing_time_ms = HAL_GetTick() - processing_start_tick;
			// Return processed buffer to free queue
			if (xQueueSend(free_sample_Buffer, &proc_buffer_index, 0) != pdPASS)
			{
				Error_Handler();
			}
		}
	}
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  BaseType_t temp_val;
  BaseType_t vib_acq_val;
  BaseType_t vib_proc_val;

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
  MX_SPI1_Init();
  // MX_USART2_UART_Init();
  MX_ADC1_Init();
  /* USER CODE BEGIN 2 */
  LIS3DSH_Init();
  /* USER CODE END 2 */

  /* Init scheduler */
  osKernelInitialize();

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

  // creating two sample buffer for vibration acquiring and processing task
  free_sample_Buffer = xQueueCreate(VIBRATION_BUFFER_COUNT, sizeof(uint8_t));
  ready_sample_Buffer = xQueueCreate(VIBRATION_BUFFER_COUNT, sizeof(uint8_t));

  if((free_sample_Buffer == NULL) || (ready_sample_Buffer == NULL))
  {
	  Error_Handler();
  }

  // Initial make both buffers available
  for(uint8_t index = 0; index < VIBRATION_BUFFER_COUNT; index++)
  {
	  if(xQueueSend(free_sample_Buffer, &index, 0) != pdPASS)
	  {
		  Error_Handler();
	  }
  }

  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  // Creation of Temperature Task
  temp_val = xTaskCreate(TemperatureTask, "TemperatureTask", 256, NULL, 3, &temperatureTaskHandle);
  configASSERT(temp_val == pdPASS);

  // Creation of ADC value aquisation task for vibration
  vib_acq_val = xTaskCreate(VibrationAcqTask, "VibrationAcqTask", 256, NULL, 4, &vibrationAcqTaskHandle);
  configASSERT(vib_acq_val == pdPASS);

  // Creation of RMS value calculation task for vibration
  vib_proc_val = xTaskCreate(VibrationProcTask, "VibrationProcTask", 256, NULL, 3, &vibrationProcTaskHandle);
  configASSERT(vib_proc_val == pdPASS);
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
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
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
  sConfig.Channel = ADC_CHANNEL_11;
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
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_2;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
//static void MX_USART2_UART_Init(void)
//{
//
//  /* USER CODE BEGIN USART2_Init 0 */
//////
//  /* USER CODE END USART2_Init 0 */
//
//  /* USER CODE BEGIN USART2_Init 1 */
//////
//  /* USER CODE END USART2_Init 1 */
////  huart2.Instance = USART2;
////  huart2.Init.BaudRate = 115200;
////  huart2.Init.WordLength = UART_WORDLENGTH_8B;
////  huart2.Init.StopBits = UART_STOPBITS_1;
////  huart2.Init.Parity = UART_PARITY_NONE;
////  huart2.Init.Mode = UART_MODE_TX_RX;
////  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
////  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
//  if (HAL_UART_Init(&huart2) != HAL_OK)
//  {
//    Error_Handler();
//  }
//  /* USER CODE BEGIN USART2_Init 2 */
//////
//  /* USER CODE END USART2_Init 2 */
//
//}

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
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LIS3DSH_CS_GPIO_Port, LIS3DSH_CS_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOD, GPIO_PIN_12|GPIO_PIN_13|GPIO_PIN_14|GPIO_PIN_15, GPIO_PIN_RESET);

  /*Configure GPIO pin : LIS3DSH_CS_Pin */
  GPIO_InitStruct.Pin = LIS3DSH_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LIS3DSH_CS_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : PD12 PD13 PD14 PD15 */
  GPIO_InitStruct.Pin = GPIO_PIN_12|GPIO_PIN_13|GPIO_PIN_14|GPIO_PIN_15;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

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
