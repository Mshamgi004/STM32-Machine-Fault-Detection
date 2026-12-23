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
#include "timers.h"
// #include "bsp_gpio.h"
// #include "bsp_spi.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/* USER CODE BEGIN PV */
typedef struct
{
    uint32_t cycle_id;
    uint32_t timestamp_ms;
    uint32_t acquisition_duration_ms;
} VibrationBufferInfo_t;

uint32_t acquisition_cycle_id = 0U;

VibrationBufferInfo_t vib_buffer_info[VIBRATION_BUFFER_COUNT];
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
MachineStatus_t machine_status = MACHINE_NORMAL;
TimerHandle_t system_heartbeat_timer = NULL;

volatile uint8_t status_reg_value = 0;
volatile uint8_t acquisition_error = 0;
volatile uint8_t capture_complete = 0;
volatile uint32_t capture_count = 0;
volatile uint32_t wait_start_tick = 0;
volatile uint32_t sample_count = 0;

// Debug variables
volatile uint32_t acquisition_start_tick = 0;
volatile uint32_t acquisition_end_tick = 0;
volatile uint32_t acquisition_time_ms = 0;
volatile uint32_t acquisition_period_ms = 0;
volatile uint32_t previous_acquisition_start_tick = 0;

volatile uint32_t processing_start_tick = 0;
volatile uint32_t processing_end_tick = 0;
volatile uint32_t processing_time_ms = 0;

volatile uint32_t temperature_start_tick = 0;
volatile uint32_t temperature_end_tick = 0;
volatile uint32_t temperature_processing_time_ms = 0;

volatile uint32_t acq_to_proc_gap_ms;
volatile uint32_t acq_to_temp_gap_ms;

volatile uint32_t inter_cycle_gap_ms_1 = 0U;
volatile uint32_t inter_cycle_overrun_count_1 = 0U;
volatile uint8_t inter_cycle_status_reg_1 = 0U;

volatile uint32_t inter_cycle_gap_ms_2 = 0U;
volatile uint32_t inter_cycle_overrun_count_2 = 0U;
volatile uint8_t inter_cycle_status_reg_2 = 0U;

volatile uint32_t total_samples_acquired = 0U;
volatile uint32_t samples_per_second = 0U;
volatile uint32_t sampling_elapsed_ms = 0U;
volatile uint32_t in_window_overrun_count = 0U;
volatile uint32_t total_samples_processed = 0U;

volatile uint32_t samples_in_interval = 0U;
volatile uint32_t measured_interval_ms = 0U;
volatile float actual_sampling_rate_hz = 0.0f;

TaskHandle_t temperatureTaskHandle = NULL;
TaskHandle_t vibrationAcqTaskHandle = NULL;
TaskHandle_t vibrationProcTaskHandle = NULL;
TaskHandle_t systemMonitorTaskHandle = NULL;

QueueHandle_t free_buffer_index_queue = NULL;
QueueHandle_t ready_buffer_index_queue = NULL;
QueueHandle_t temperature_trigger_queue;
QueueHandle_t vibration_result_queue = NULL;
QueueHandle_t temperature_result_queue = NULL;

volatile uint32_t processing_cycle_id;
volatile uint32_t processing_capture_timestamp;

volatile uint32_t temperature_cycle_id;
volatile uint32_t temperature_trigger_timestamp;


#define SAMPLE_TEST_DURATION 10
volatile uint32_t sample_count_log[SAMPLE_TEST_DURATION] = {0};
volatile uint32_t interval_time_log[SAMPLE_TEST_DURATION] = {0};
volatile uint32_t data_dump_count = 0;
volatile uint8_t sample_test_complete = 0;

volatile uint32_t monitor_cycle_id = 0U;

volatile uint32_t sensor_wait_count[VIBRATION_BUFFER_COUNT] = {0U};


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
void SystemMonitorTask(void *arg);

/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

///* Private user code ---------------------------------------------------------*/
///* USER CODE BEGIN 0 */
void TemperatureTask(void *arg)
{
	// TickType_t lastWakeTime = xTaskGetTickCount();    // schedule the next execution based on fixed time
	VibrationBufferInfo_t vib_trigger_info;
	TemperatureData_t temperature_result;

	while(1)
	{
		if (xQueueReceive(temperature_trigger_queue, &vib_trigger_info, portMAX_DELAY) == pdPASS)
		{
			temperature_start_tick = HAL_GetTick();

			temperature_cycle_id = vib_trigger_info.cycle_id;
			temperature_trigger_timestamp  = vib_trigger_info.timestamp_ms;
			acq_to_temp_gap_ms = temperature_start_tick - temperature_trigger_timestamp;
			// Read NTC thermistor ADC value
			NTC_ReadADC();
			// Calculate NTC resistance
			NTC_CalculateResistance();
			// Calculate temperature
			NTC_CalculateTemperature();
			// Temperature classification
			temperature_status = Temperature_Classify(ntc_temperature_celsius);

			temperature_result.cycle_id = vib_trigger_info.cycle_id;
			temperature_result.timestamp_ms = vib_trigger_info.timestamp_ms;
			temperature_result.temperature_c = ntc_temperature_celsius;
			temperature_result.status = temperature_status;

			temperature_end_tick = HAL_GetTick();
			temperature_processing_time_ms = temperature_end_tick - temperature_start_tick;
			acq_to_temp_gap_ms = temperature_start_tick - acquisition_end_tick;

            // Publish temperature result
            if (xQueueSend(temperature_result_queue, &temperature_result, 0) != pdPASS)
            {
                Error_Handler();
            }
		}
		// vTaskDelayUntil(&lastWakeTime, pdMS_TO_TICKS(1000));
	}
}


void VibrationAcqTask(void *arg)
{
	uint8_t acq_buffer_index = 0;    // store buffer indices sent from the queue
	uint32_t previous_start_tick = 0; // debug variable to store the previous acquisition period
	// TickType_t last_wake_time = xTaskGetTickCount(); // get current FreeRTOS tick count

	uint32_t sampling_start_tick = HAL_GetTick();
	uint32_t previous_sample_total = 0;


	while(1)
	{
	  if(xQueueReceive(free_buffer_index_queue, &acq_buffer_index, portMAX_DELAY) == pdPASS)
	  {
		  // Assign cycle ID
		  acquisition_cycle_id++;
		  vib_buffer_info[acq_buffer_index].cycle_id = acquisition_cycle_id;
		  // Reset acquisition variables
		  sample_count = 0;
		  acquisition_error = 0;
		  capture_complete = 0;
		  acquisition_start_tick = HAL_GetTick();

		  if (acquisition_cycle_id > 1U)
		  {
		      acquisition_period_ms = acquisition_start_tick - previous_start_tick;    // calculate acquisition period ms
		  }
		  previous_start_tick = acquisition_start_tick;    // saving the current acquisition start timestamp so that it becomes the previous timestamp
		  // Acquire 400 accelerometer samples
		  while (sample_count < NUM_SAMPLES)
		  {
			  status_reg_value = 0;
			  wait_start_tick = HAL_GetTick();

			  // Wait until new XYZ data is available
			  while ((status_reg_value & LIS3DSH_ZYXDA) == 0)
			  {
				  // returns 0x0F value from reading the required bits for XYZ coordinate reading from LIS3DSH status register
				  status_reg_value = LIS3DSH_ReadRegister(LIS3DSH_STATUS_REG);
				  // Check data ready timeout and break the polling loop
				  if ((HAL_GetTick() - wait_start_tick) >= LIS3DSH_DATA_READY_TIMEOUT)
				  {
					  acquisition_error = 1;
					  break;
				  }

				  // Allow lower-priority tasks to execute
				  // only when accelerometer data is not ready
				  if ((status_reg_value & LIS3DSH_ZYXDA) == 0)
				  {
					  sensor_wait_count[acq_buffer_index]++;
					  vTaskDelay(1);
				  }
			  }

			  // break out of outer loop if acquisition_error occurs
			  if (acquisition_error != 0)
			  {
				  break;
			  }

			  if ((status_reg_value & LIS3DSH_ZYXOR) != 0U)
			  {
			      in_window_overrun_count++;
			  }
			  // Read and store XYZ sample in acquired buffer based on index
			  LIS3DSH_ReadXYZ(&accel_samples[acq_buffer_index][sample_count]);
			  sample_count++;
			  total_samples_acquired++;

//			  sampling_elapsed_ms = HAL_GetTick() - sampling_start_tick;
//
//			  if (sampling_elapsed_ms >= 1000U)
//			  {
//				  samples_per_second = total_samples_acquired - previous_sample_total;
//			      previous_sample_total = total_samples_acquired;
//			      sampling_start_tick = HAL_GetTick();
//			  }
			  uint32_t current_tick = HAL_GetTick();

			  sampling_elapsed_ms = current_tick - sampling_start_tick;

			  if (sampling_elapsed_ms >= 1000U)
			  {
			      samples_in_interval = total_samples_acquired - previous_sample_total;
			      measured_interval_ms = sampling_elapsed_ms;
			      // check actual sampling rate of ODR
			      actual_sampling_rate_hz = ((float)samples_in_interval * 1000.0f) / measured_interval_ms;

			      if (data_dump_count < SAMPLE_TEST_DURATION)
				  {
					  sample_count_log[data_dump_count] = samples_in_interval;
					  interval_time_log[data_dump_count] = measured_interval_ms;
					  data_dump_count++;
					  if (data_dump_count == SAMPLE_TEST_DURATION)
					  {
						  sample_test_complete = 1;
					  }
				  }
			      previous_sample_total = total_samples_acquired;
			      sampling_start_tick = current_tick;
			  }
		  }

		  acquisition_end_tick = HAL_GetTick();
		  acquisition_time_ms = acquisition_end_tick - acquisition_start_tick;    // put for debug purpose to calculate the max time . Currently it is approx 977 ms.

		  // Process only after successful acquisition
		  if ((acquisition_error == 0) && (sample_count == NUM_SAMPLES))
		  {
			  capture_complete = 1;
			  capture_count++;

			  vib_buffer_info[acq_buffer_index].timestamp_ms = acquisition_end_tick;
			  vib_buffer_info[acq_buffer_index].acquisition_duration_ms = acquisition_time_ms;

			  // Transfer ownership of queue index to temperature task
			  if (xQueueSend(temperature_trigger_queue, &vib_buffer_info[acq_buffer_index], 0) != pdPASS)
			  {
			      Error_Handler();
			  }
              // Transfer ownership of queue index to processing task
              if (xQueueSend(ready_buffer_index_queue, &acq_buffer_index, 0) != pdPASS)
              {
                  Error_Handler();
              }
		  }
		  else
		  {
	          // Return incomplete buffer to free queue
			  if (xQueueSend(free_buffer_index_queue, &acq_buffer_index, 0) != pdPASS)
			  {
				 Error_Handler();
			  }
		  }

		  // Measure the gap after acquisition completion
		  inter_cycle_gap_ms_1 = HAL_GetTick() - acquisition_end_tick;

		  // Check accelerometer STATUS register
		  inter_cycle_status_reg_1 = LIS3DSH_ReadRegister(LIS3DSH_STATUS_REG);

		  // Check for data overrun
		  if ((inter_cycle_status_reg_1 & LIS3DSH_ZYXOR) != 0U)
		  {
		      inter_cycle_overrun_count_1++;
		  }

		  //vTaskDelay(pdMS_TO_TICKS(100));
		  // vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(1000));

		  // Measure the gap after acquisition completion
		  inter_cycle_gap_ms_2 = HAL_GetTick() - acquisition_end_tick;

		  // Check accelerometer STATUS register
		  inter_cycle_status_reg_2 = LIS3DSH_ReadRegister(LIS3DSH_STATUS_REG);

		  // Check for data overrun
		  if ((inter_cycle_status_reg_2 & LIS3DSH_ZYXOR) != 0U)
		  {
		      inter_cycle_overrun_count_2++;
		  }
	   }
	}
}


void VibrationProcTask(void *arg)
{
	uint8_t proc_buffer_index = 0;    // store buffer indices
	VibrationData_t vibration_result;

	while(1)
	{
		if(xQueueReceive(ready_buffer_index_queue, &proc_buffer_index, portMAX_DELAY) == pdPASS)
		{
			if(proc_buffer_index >= VIBRATION_BUFFER_COUNT)
			{
				Error_Handler();
			}

			processing_cycle_id = vib_buffer_info[proc_buffer_index].cycle_id;
			processing_capture_timestamp = vib_buffer_info[proc_buffer_index].timestamp_ms;

			processing_start_tick = HAL_GetTick();
//			acq_to_proc_gap_ms = processing_start_tick - acquisition_end_tick;
			acq_to_proc_gap_ms = processing_start_tick - processing_capture_timestamp;

			rms_3d_g = Vibration_CalculateRMS(accel_samples[proc_buffer_index]);

			// Classify vibration
			if (rms_3d_g >= 0.0f)
			{
				vibration_status = Vibration_Classify(rms_3d_g);
				vibration_result.cycle_id = processing_cycle_id;
				vibration_result.timestamp_ms = processing_capture_timestamp;
			    vibration_result.acquisition_duration_ms = vib_buffer_info[proc_buffer_index].acquisition_duration_ms;
				vibration_result.rms_g = rms_3d_g;
				vibration_result.status = vibration_status;
			}
			processing_end_tick = HAL_GetTick();
			processing_time_ms = processing_end_tick - processing_start_tick;   // put for debug purpose to calculate the max time . Currently it is 5 ms.
			// Return processed buffer index back to free queue for next cycle
			if (xQueueSend(free_buffer_index_queue, &proc_buffer_index, 0) != pdPASS)
			{
				Error_Handler();
			}

			// Publish valid vibration result
			if (rms_3d_g >= 0.0f)
			{
				if (xQueueSend(vibration_result_queue, &vibration_result, 0) != pdPASS)
				{
					Error_Handler();
				}
			}
		}
	}
}

void SystemMonitorTask(void *arg)
{
    VibrationData_t vibration_result;
    TemperatureData_t temperature_result;

    while (1)
    {
        // Receive vibration result
        xQueueReceive(vibration_result_queue, &vibration_result, portMAX_DELAY);

        // Receive temperature result
        xQueueReceive(temperature_result_queue, &temperature_result, portMAX_DELAY);

        // Synchronize both sensor results
        while (vibration_result.cycle_id != temperature_result.cycle_id)
        {
            if (vibration_result.cycle_id < temperature_result.cycle_id)
            {
                xQueueReceive(vibration_result_queue, &vibration_result, portMAX_DELAY);
            }
            else
            {
                xQueueReceive(temperature_result_queue, &temperature_result, portMAX_DELAY);
            }
        }

        // Update synchronized cycle ID
        monitor_cycle_id = vibration_result.cycle_id;

        // Determine overall machine health
        machine_status = Machine_Classify(vibration_result.status, temperature_result.status);

        // Update machine health LEDs
        Machine_UpdateLED(machine_status);

        // Generate heart-beat for successful acquisition for every sample aquired as per the data
        if (vibration_result.acquisition_duration_ms <= ACQUISITION_DEADLINE_MS)
		{
			HAL_GPIO_WritePin(GPIOD, GPIO_PIN_12, GPIO_PIN_SET);
			if (xTimerReset(system_heartbeat_timer, 0) != pdPASS)
			{
				HAL_GPIO_WritePin(GPIOD, GPIO_PIN_12, GPIO_PIN_RESET);
			}
		}
    }
}

void Heartbeat_TimerCallback(TimerHandle_t xTimer)
{
    (void)xTimer;
    HAL_GPIO_WritePin(GPIOD, GPIO_PIN_12, GPIO_PIN_RESET);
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

  /* MCU Configuration-------------------------------------------------------- */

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
  system_heartbeat_timer = xTimerCreate("HeartbeatTimer", pdMS_TO_TICKS(HEARTBEAT_PULSE_MS), pdFALSE, NULL, Heartbeat_TimerCallback);

  if (system_heartbeat_timer == NULL)
  {
      Error_Handler();
  }
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */

  // creating two sample buffer for vibration acquiring and processing task
  free_buffer_index_queue = xQueueCreate(VIBRATION_BUFFER_COUNT, sizeof(uint8_t));
  ready_buffer_index_queue = xQueueCreate(VIBRATION_BUFFER_COUNT, sizeof(uint8_t));
  // creating the queue for synchronization between vibration task and temperature task
  temperature_trigger_queue = xQueueCreate(VIBRATION_BUFFER_COUNT, sizeof(VibrationBufferInfo_t));
  // creating the queue for sharing the temperature and vibration data
  vibration_result_queue = xQueueCreate(SENSOR_RESULT_QUEUE_LENGTH, sizeof(VibrationData_t));
  temperature_result_queue = xQueueCreate(SENSOR_RESULT_QUEUE_LENGTH, sizeof(TemperatureData_t));

  if (temperature_trigger_queue == NULL)
  {
      Error_Handler();
  }

  if((free_buffer_index_queue == NULL) || (ready_buffer_index_queue == NULL))
  {
	  Error_Handler();
  }

  if ((vibration_result_queue == NULL) || (temperature_result_queue == NULL))
  {
      Error_Handler();
  }

  // Initial make both buffers available
  for(uint8_t index = 0; index < VIBRATION_BUFFER_COUNT; index++)
  {
	  if(xQueueSend(free_buffer_index_queue, &index, 0) != pdPASS)
	  {
		  Error_Handler();
	  }
  }

  /* USER CODE END RTOS_QUEUES */
  BaseType_t temp_val;
  BaseType_t vib_acq_val;
  BaseType_t vib_proc_val;
  BaseType_t mach_health_status;
  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  // Creation of Temperature Task
  temp_val = xTaskCreate(TemperatureTask, "TemperatureTask", 256, NULL, 3, &temperatureTaskHandle);
  configASSERT(temp_val == pdPASS);

  // Creation of ADC value acquisition task for vibration
  vib_acq_val = xTaskCreate(VibrationAcqTask, "VibrationAcqTask", 256, NULL, 4, &vibrationAcqTaskHandle);
  configASSERT(vib_acq_val == pdPASS);

  // Creation of RMS value calculation task for vibration
  vib_proc_val = xTaskCreate(VibrationProcTask, "VibrationProcTask", 256, NULL, 3, &vibrationProcTaskHandle);
  configASSERT(vib_proc_val == pdPASS);

  // Combined health monitoring task for end user notifications
  mach_health_status =  xTaskCreate(SystemMonitorTask, "SystemMonitorTask", 256, NULL, 2, &systemMonitorTaskHandle);
  configASSERT(mach_health_status == pdPASS);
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
