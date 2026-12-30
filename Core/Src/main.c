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
#include <stdio.h>
#include <string.h>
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
    RTC_Timestamp_t rtc_timestamp;
} VibrationBufferInfo_t;

typedef struct
{
    uint32_t cycle_id;
    RTC_Timestamp_t rtc_timestamp;
    float velocity_rms_mmps;
    float temperature_c;
    uint8_t vibration_status;
    uint8_t temperature_status;
    uint8_t machine_status;
} LoggerData_t;


uint32_t acquisition_cycle_id = 0;
VibrationBufferInfo_t vib_buffer_info[VIBRATION_BUFFER_COUNT];
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
SPI_HandleTypeDef hspi1;
UART_HandleTypeDef huart2;
ADC_HandleTypeDef hadc1;
IWDG_HandleTypeDef hiwdg;
RTC_HandleTypeDef hrtc;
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
TaskHandle_t systemloggerTaskHandle = NULL;

QueueHandle_t free_buffer_index_queue = NULL;
QueueHandle_t ready_buffer_index_queue = NULL;
QueueHandle_t temperature_trigger_queue;
QueueHandle_t vibration_result_queue = NULL;
QueueHandle_t temperature_result_queue = NULL;
QueueHandle_t logger_queue = NULL;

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

volatile uint32_t temperature_period_ms = 0U;


volatile uint8_t watchdog_test_flag = 0U;
volatile uint8_t watchdog_reset_detected = 0U;

volatile uint32_t watchdog_refresh_count = 0U;
volatile uint32_t watchdog_refresh_tick = 0U;
volatile uint32_t watchdog_refresh_interval_ms = 0U;

volatile uint32_t rtc_backup_value = 0U;

volatile uint32_t logger_received_count = 0U;
volatile uint32_t logger_cycle_id = 0U;
volatile uint32_t logger_sent_count = 0U;
volatile uint32_t logger_dropped_count = 0U;
volatile uint32_t logger_tx_count = 0U;
volatile uint32_t logger_tx_error_count = 0U;
volatile uint32_t logger_format_error_count = 0U;

volatile uint32_t logger_record_size = sizeof(LoggerData_t);

static uint32_t flash_write_address = FAULT_FLASH_START_ADDRESS;
volatile uint32_t flash_record_count = 0U;

volatile uint32_t flash_write_error_count = 0U;

volatile uint8_t flash_dump_request = 0U;

// Structures to store the calendar values read from the RTC hardware.
//RTC_TimeTypeDef rtc_time = {0};
//RTC_DateTypeDef rtc_date = {0};

/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* USER CODE END PD */


/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_SPI1_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_ADC1_Init(void);
static void MX_IWDG_Init(void);
static void MX_RTC_Init(void);
void RTC_ReadTimestamp(RTC_Timestamp_t *timestamp);
void StartDefaultTask(void *argument);
static void Flash_Init(void);
static HAL_StatusTypeDef Flash_StoreRecord(const LoggerData_t *record);
static void Flash_DumpRecords(void);

/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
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

			// Debug variables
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
	uint32_t sampling_start_tick = HAL_GetTick();  // debug variable to start tick
	uint32_t previous_sample_total = 0;


	while(1)
	{
	  if(xQueueReceive(free_buffer_index_queue, &acq_buffer_index, portMAX_DELAY) == pdPASS)       // receive the index value from queue to start processing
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
			  // debug condition
			  if ((status_reg_value & LIS3DSH_ZYXOR) != 0U)
			  {
			      in_window_overrun_count++;
			  }
			  // Read and store XYZ sample in acquired buffer based on index
			  LIS3DSH_ReadXYZ(&accel_samples[acq_buffer_index][sample_count]);
			  sample_count++;
			  total_samples_acquired++;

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
			  RTC_ReadTimestamp(&vib_buffer_info[acq_buffer_index].rtc_timestamp);

			  // Transfer ownership of queue index to temperature task for synchronization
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
	   }
	}
}


void VibrationProcTask(void *arg)
{
	uint8_t proc_buffer_index = 0;    // store buffer indices
	VibrationData_t vibration_result;  // store vibration data result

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
			acq_to_proc_gap_ms = processing_start_tick - processing_capture_timestamp;

			// rms_3d_g = Vibration_CalculateRMS(accel_samples[proc_buffer_index]);
			velocity_rms_max_mmps = Vibration_CalculateVelocityRMS(accel_samples[proc_buffer_index]);

			// Classify vibration
			if (velocity_rms_max_mmps >= 0.0f)
			{
			    vibration_status = Vibration_Classify(velocity_rms_max_mmps);
			    vibration_result.velocity_rms_mmps = velocity_rms_max_mmps;
			    vibration_result.cycle_id = processing_cycle_id;
			    vibration_result.timestamp_ms = processing_capture_timestamp;
			    vibration_result.acquisition_duration_ms = vib_buffer_info[proc_buffer_index].acquisition_duration_ms;
			    vibration_result.rtc_timestamp = vib_buffer_info[proc_buffer_index].rtc_timestamp;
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
			if (velocity_rms_max_mmps >= 0.0f)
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
    LoggerData_t logger_data;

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

//        // Read RTC calendar
//        RTC_ReadCalendar();

//        uint8_t uart_message[] = "UART transmission successful\r\n";
//
//        if (HAL_UART_Transmit(&huart2,
//                              uart_message,
//                              sizeof(uart_message) - 1,
//                              100U) != HAL_OK)
//        {
//            Error_Handler();
//        }

        // Determine overall machine health
        machine_status = Machine_Classify(vibration_result.status, temperature_result.status);

        // Update machine health LEDs
        Machine_UpdateLED(machine_status);

        // Prepare synchronized sensor data for logging
        logger_data.cycle_id = vibration_result.cycle_id;
        logger_data.rtc_timestamp = vibration_result.rtc_timestamp;
        logger_data.velocity_rms_mmps = vibration_result.velocity_rms_mmps;
        logger_data.temperature_c = temperature_result.temperature_c;
        logger_data.temperature_status = (uint8_t)temperature_result.status;
        logger_data.vibration_status = (uint8_t)vibration_result.status;
        logger_data.machine_status = (uint8_t)machine_status;

        // Publish synchronized data to LoggerTask
        if (xQueueSend(logger_queue, &logger_data, 0) == pdPASS)
        {
            logger_sent_count++;
        }
        else
        {
            logger_dropped_count++;
        }

        // Generate heart-beat for successful acquisition for every sample acquired as per the data
        if (vibration_result.acquisition_duration_ms <= ACQUISITION_DEADLINE_MS)
		{
			HAL_GPIO_WritePin(GPIOD, GPIO_PIN_12, GPIO_PIN_SET);
			if (xTimerReset(system_heartbeat_timer, 0) != pdPASS)
			{
				HAL_GPIO_WritePin(GPIOD, GPIO_PIN_12, GPIO_PIN_RESET);
			}
		}

        // Refresh watch-dog after successful monitoring cycle
        if (watchdog_test_flag == 0U)
        {
        	// IWDG counter reload for next cycle
            if (HAL_IWDG_Refresh(&hiwdg) == HAL_OK)
            {
                uint32_t current_tick = HAL_GetTick();
                if (watchdog_refresh_count > 0U)
                {
                    watchdog_refresh_interval_ms = current_tick - watchdog_refresh_tick;
                }
                watchdog_refresh_tick = current_tick;
                watchdog_refresh_count++;
            }
            else
            {
            	Error_Handler();
            }
        }
    }
}

void SystemLoggerTask(void *arg)
{
	LoggerData_t logger_data;
	char tx_buffer[LOGGER_TX_BUFFER_SIZE];
	int tx_length;
	uint8_t rx_data = 0;
	const char logger_header[] =
	        "\r\n"
	        "============================================================\r\n"
	        "           MACHINE FAULT DETECTION SYSTEM\r\n"
	        "============================================================\r\n"
	        "TIMESTAMP            VELOCITY RMS (mm/s)    TEMPERATURE (C)\r\n"
	        "------------------------------------------------------------\r\n";

	// Transmit header once during task startup */
	if (HAL_UART_Transmit(&huart2, (uint8_t *)logger_header, sizeof(logger_header) - 1U, LOGGER_UART_TIMEOUT_MS) != HAL_OK)
	{
		logger_tx_error_count++;
	}

    while (1)
    {
    	// Receive UART command from Python
		if (HAL_UART_Receive(&huart2, &rx_data, 1U, 10U) == HAL_OK)
		{
			if (rx_data == 'D')
			{
				flash_dump_request = 1U;
			}
		}

		// Dump stored Flash records on request
		if (flash_dump_request == 1U)
		{
			Flash_DumpRecords();
		}

        if (xQueueReceive(logger_queue, &logger_data, portMAX_DELAY) == pdPASS)
        {
            logger_received_count++;
            logger_cycle_id = logger_data.cycle_id;

            if ((logger_data.machine_status == MACHINE_ABNORMAL) || (logger_data.machine_status == MACHINE_CRITICAL))
			{
//				Flash_StoreRecord(&logger_data);
            	if (Flash_StoreRecord(&logger_data) != HAL_OK)
				{
					flash_write_error_count = flash_write_error_count + 1U;
				}
			}

            // Format synchronized sensor measurements
			tx_length = snprintf(tx_buffer, sizeof(tx_buffer), "%04u-%02u-%02u %02u:%02u:%02u %20.2f %18.2f\r\n",
				2000U + (unsigned int)logger_data.rtc_timestamp.year,
				(unsigned int)logger_data.rtc_timestamp.month,
				(unsigned int)logger_data.rtc_timestamp.date,
				(unsigned int)logger_data.rtc_timestamp.hours,
				(unsigned int)logger_data.rtc_timestamp.minutes,
				(unsigned int)logger_data.rtc_timestamp.seconds,
				logger_data.velocity_rms_mmps,
				logger_data.temperature_c);

			if ((tx_length > 0) && ((size_t)tx_length < sizeof(tx_buffer)))
			{
				if (HAL_UART_Transmit(&huart2, (uint8_t *)tx_buffer, (uint16_t)tx_length, LOGGER_UART_TIMEOUT_MS) == HAL_OK)
				{
					logger_tx_count++;
				}
				else
				{
					logger_tx_error_count++;
				}
			}
			else
			{
				logger_format_error_count++;
			}
        }
    }
}

void Heartbeat_TimerCallback(TimerHandle_t xTimer)
{
    (void)xTimer;
    HAL_GPIO_WritePin(GPIOD, GPIO_PIN_12, GPIO_PIN_RESET);
}


void RTC_ReadTimestamp(RTC_Timestamp_t *timestamp)
{
    RTC_TimeTypeDef rtc_time = {0};
    RTC_DateTypeDef rtc_date = {0};

    if (timestamp == NULL)
    {
        Error_Handler();
    }

    if (HAL_RTC_GetTime(&hrtc, &rtc_time, RTC_FORMAT_BIN) != HAL_OK)
    {
        Error_Handler();
    }

    if (HAL_RTC_GetDate(&hrtc, &rtc_date, RTC_FORMAT_BIN) != HAL_OK)
    {
        Error_Handler();
    }

    timestamp->hours   = rtc_time.Hours;
    timestamp->minutes = rtc_time.Minutes;
    timestamp->seconds = rtc_time.Seconds;
    timestamp->date    = rtc_date.Date;
    timestamp->month   = rtc_date.Month;
    timestamp->year    = rtc_date.Year;
}

static void Flash_Init(void)
{
    uint32_t index;           // track which byte we are currently checking in record
    const uint8_t *read_data;      // read the actual contents of Flash memory

    flash_write_address = FAULT_FLASH_START_ADDRESS;    // initiliaze the flash address
    flash_record_count = 0;

    // check if sufficient memory is available
    while (flash_write_address + sizeof(LoggerData_t) - 1 <= FAULT_FLASH_END_ADDRESS)
    {
    	read_data = (const uint8_t *)flash_write_address;    // type-casting to pointer to access the actual memory contents at that address.
        index = 0;

        // checking individual bytes
        while (index < sizeof(LoggerData_t))
        {
        	// break if found any erased Flash byte is present in index
            if (read_data[index] != 0xFF)
            {
                break;    // exit the byte checking loop
            }

            // move to next index
            index = index + 1;
        }

        if (index == sizeof(LoggerData_t))
        {
            break;     // exit the record checking loop is all record found in index are empty
        }
        flash_record_count = flash_record_count + 1;
        // Move to the next record
        flash_write_address = flash_write_address + sizeof(LoggerData_t);
    }
}

static HAL_StatusTypeDef Flash_StoreRecord(const LoggerData_t *record)
{
    uint32_t data;
    uint32_t index;
    const uint8_t *record_data;
    HAL_StatusTypeDef status;

    if (record == NULL)
    {
        return HAL_ERROR;
    }

    if (flash_write_address + sizeof(LoggerData_t) - 1U > FAULT_FLASH_END_ADDRESS)
    {
        return HAL_ERROR;
    }

    record_data = (const uint8_t *)record;

    if (HAL_FLASH_Unlock() != HAL_OK)
    {
        return HAL_ERROR;
    }

    for (index = 0U; index < sizeof(LoggerData_t); index = index + 4U)
    {
        memcpy(&data, &record_data[index], sizeof(data));
        status = HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, flash_write_address + index, data);

        if (status != HAL_OK)
        {
            HAL_FLASH_Lock();
            Flash_Init();
            return status;
        }
    }

    HAL_FLASH_Lock();

    flash_write_address = flash_write_address + sizeof(LoggerData_t);
    flash_record_count = flash_record_count + 1U;

    return HAL_OK;
}

static void Flash_DumpRecords(void)
{
    static uint32_t index = 0U;
    const LoggerData_t *record;
    char tx_buffer[128];
    int tx_length;

    if (index >= flash_record_count)
    {
        index = 0U;
        flash_dump_request = 0U;
        return;
    }

    record = (const LoggerData_t *)(FAULT_FLASH_START_ADDRESS +
                                   index * sizeof(LoggerData_t));

    tx_length = snprintf(tx_buffer, sizeof(tx_buffer),
                         "FAULT,%04u-%02u-%02u %02u:%02u:%02u,"
                         "%.2f,%.2f,%u,%u,%u\r\n",
                         2000U + (unsigned int)record->rtc_timestamp.year,
                         (unsigned int)record->rtc_timestamp.month,
                         (unsigned int)record->rtc_timestamp.date,
                         (unsigned int)record->rtc_timestamp.hours,
                         (unsigned int)record->rtc_timestamp.minutes,
                         (unsigned int)record->rtc_timestamp.seconds,
                         record->velocity_rms_mmps,
                         record->temperature_c,
                         (unsigned int)record->vibration_status,
                         (unsigned int)record->temperature_status,
                         (unsigned int)record->machine_status);

    if ((tx_length > 0) && (tx_length < (int)sizeof(tx_buffer)))
    {
        if (HAL_UART_Transmit(&huart2,
                              (uint8_t *)tx_buffer,
                              (uint16_t)tx_length,
                              100U) == HAL_OK)
        {
            index = index + 1U;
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

  /* USER CODE BEGIN 1 */
  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */
  // Check whether the previous reset was caused by IWDG
  if (__HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST) != RESET)
  {
      watchdog_reset_detected = 1U;
  }
  // Clear reset flags after recording the reset reason
  __HAL_RCC_CLEAR_RESET_FLAGS();
  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_SPI1_Init();
  MX_USART2_UART_Init();
  MX_ADC1_Init();
  MX_IWDG_Init();
  MX_RTC_Init();
  /* USER CODE BEGIN 2 */
  LIS3DSH_Init();
  Flash_Init();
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
  // creating two sample buffer to process index for vibration acquiring and processing task
  free_buffer_index_queue = xQueueCreate(VIBRATION_BUFFER_COUNT, sizeof(uint8_t));
  ready_buffer_index_queue = xQueueCreate(VIBRATION_BUFFER_COUNT, sizeof(uint8_t));
  // creating the queue for synchronization between vibration task and temperature task
  temperature_trigger_queue = xQueueCreate(VIBRATION_BUFFER_COUNT, sizeof(VibrationBufferInfo_t));
  // creating the queue for sending final calculated temperature and vibration data
  vibration_result_queue = xQueueCreate(SENSOR_RESULT_QUEUE_LENGTH, sizeof(VibrationData_t));
  temperature_result_queue = xQueueCreate(SENSOR_RESULT_QUEUE_LENGTH, sizeof(TemperatureData_t));
  // creating the queue for logging final results in UART data
  logger_queue = xQueueCreate(LOGGER_QUEUE_LENGTH, sizeof(LoggerData_t));

  if((free_buffer_index_queue == NULL) || (ready_buffer_index_queue == NULL))
  {
	  Error_Handler();
  }

  if (temperature_trigger_queue == NULL)
  {
	  Error_Handler();
  }

  if ((vibration_result_queue == NULL || temperature_result_queue == NULL))
  {
      Error_Handler();
  }

  if (logger_queue == NULL)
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

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  BaseType_t temp_val;
  BaseType_t vib_acq_val;
  BaseType_t vib_proc_val;
  BaseType_t mach_health_status;
  BaseType_t logger_task_status;

  // Creation of Temperature Task
  temp_val = xTaskCreate(TemperatureTask, "TemperatureTask", 256, NULL, 3, &temperatureTaskHandle);
  configASSERT(temp_val == pdPASS);

  // Creation of acquisition task for vibration
  vib_acq_val = xTaskCreate(VibrationAcqTask, "VibrationAcqTask", 256, NULL, 4, &vibrationAcqTaskHandle);
  configASSERT(vib_acq_val == pdPASS);

  // Creation of RMS value calculation task for vibration
  vib_proc_val = xTaskCreate(VibrationProcTask, "VibrationProcTask", 256, NULL, 3, &vibrationProcTaskHandle);
  configASSERT(vib_proc_val == pdPASS);

  // Combined health monitoring task for end user notifications
  mach_health_status = xTaskCreate(SystemMonitorTask, "SystemMonitorTask", 256, NULL, 2, &systemMonitorTaskHandle);
  configASSERT(mach_health_status == pdPASS);

  // Combined system logging task for data visualization
  logger_task_status = xTaskCreate(SystemLoggerTask, "SystemLoggerTask", 512, NULL, 1, &systemloggerTaskHandle);
  configASSERT(logger_task_status == pdPASS);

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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI|RCC_OSCILLATORTYPE_LSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.LSIState = RCC_LSI_ON;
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
  * @brief IWDG Initialization Function
  * @param None
  * @retval None
  */
static void MX_IWDG_Init(void)
{

  /* USER CODE BEGIN IWDG_Init 0 */

  /* USER CODE END IWDG_Init 0 */

  /* USER CODE BEGIN IWDG_Init 1 */

  /* USER CODE END IWDG_Init 1 */
  hiwdg.Instance = IWDG;
  hiwdg.Init.Prescaler = IWDG_PRESCALER_64;
  hiwdg.Init.Reload = 1499;
  if (HAL_IWDG_Init(&hiwdg) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN IWDG_Init 2 */

  /* USER CODE END IWDG_Init 2 */

}

/**
  * @brief RTC Initialization Function
  * @param None
  * @retval None
  */
static void MX_RTC_Init(void)
{

  /* USER CODE BEGIN RTC_Init 0 */

  /* USER CODE END RTC_Init 0 */

  RTC_TimeTypeDef sTime = {0};
  RTC_DateTypeDef sDate = {0};

  /* USER CODE BEGIN RTC_Init 1 */

  /* USER CODE END RTC_Init 1 */

  /** Initialize RTC Only
  */
  hrtc.Instance = RTC;
  hrtc.Init.HourFormat = RTC_HOURFORMAT_24;
  hrtc.Init.AsynchPrediv = 127;
  hrtc.Init.SynchPrediv = 249;
  hrtc.Init.OutPut = RTC_OUTPUT_DISABLE;
  hrtc.Init.OutPutPolarity = RTC_OUTPUT_POLARITY_HIGH;
  hrtc.Init.OutPutType = RTC_OUTPUT_TYPE_OPENDRAIN;
  if (HAL_RTC_Init(&hrtc) != HAL_OK)
  {
    Error_Handler();
  }

  /* USER CODE BEGIN Check_RTC_BKUP */
  rtc_backup_value = HAL_RTCEx_BKUPRead(&hrtc, RTC_BKP_DR0);

  if (rtc_backup_value == RTC_INIT_MAGIC)
  {
      return;
  }
  /* USER CODE END Check_RTC_BKUP */

  /** Initialize RTC and set the Time and Date
  */
  sTime.Hours = 0x12;
  sTime.Minutes = 0x3;
  sTime.Seconds = 0x20;
  sTime.DayLightSaving = RTC_DAYLIGHTSAVING_NONE;
  sTime.StoreOperation = RTC_STOREOPERATION_RESET;
  if (HAL_RTC_SetTime(&hrtc, &sTime, RTC_FORMAT_BCD) != HAL_OK)
  {
    Error_Handler();
  }
  sDate.WeekDay = RTC_WEEKDAY_MONDAY;
  sDate.Month = RTC_MONTH_DECEMBER;
  sDate.Date = 0x28;
  sDate.Year = 0x26;

  if (HAL_RTC_SetDate(&hrtc, &sDate, RTC_FORMAT_BCD) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN RTC_Init 2 */
  HAL_PWR_EnableBkUpAccess();
  HAL_RTCEx_BKUPWrite(&hrtc, RTC_BKP_DR0, RTC_INIT_MAGIC);
  /* USER CODE END RTC_Init 2 */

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
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */
//////////
  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */
//////////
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
//////////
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
