/* Includes ---------------------------------------------------------- */
#include "app_task.h"
#include <stdio.h>

/* FreeRTOS headers */
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "timers.h"

/* Sensor headers */
#include "lis3dsh.h"
#include "ntc.h"

/* Application headers */
#include "vibration.h"
#include "temperature.h"
#include "machine_health.h"
#include "flash_storage.h"
#include "system_services.h"

/* External variables ------------------------------------------------ */
extern UART_HandleTypeDef huart2;
extern IWDG_HandleTypeDef hiwdg;

/* Private data types ------------------------------------------------ */

/* Private task declarations ----------------------------------------- */
static void VibrationAcqTask(void *arg);
static void VibrationProcTask(void *arg);
static void TemperatureTask(void *arg);
static void SystemMonitorTask(void *arg);
static void SystemLoggerTask(void *arg);

/* FreeRTOS queue handles -------------------------------------------- */
static QueueHandle_t free_buffer_index_queue = NULL;
static QueueHandle_t ready_buffer_index_queue = NULL;

static QueueHandle_t temperature_trigger_queue = NULL;

static QueueHandle_t vibration_result_queue = NULL;
static QueueHandle_t temperature_result_queue = NULL;

static QueueHandle_t logger_queue = NULL;

/* FreeRTOS task handles --------------------------------------------- */
static TaskHandle_t vibrationAcqTaskHandle = NULL;
static TaskHandle_t vibrationProcTaskHandle = NULL;
static TaskHandle_t temperatureTaskHandle = NULL;
static TaskHandle_t systemMonitorTaskHandle = NULL;
static TaskHandle_t systemloggerTaskHandle = NULL;


/* Debug variables --------------------------------------------------- */
static uint32_t acquisition_cycle_id = 0U;

static volatile uint8_t status_reg_value = 0U;
static volatile uint8_t acquisition_error = 0U;
static volatile uint8_t capture_complete = 0U;

static volatile uint32_t capture_count = 0U;
static volatile uint32_t wait_start_tick = 0U;
static volatile uint32_t sample_count = 0U;

static volatile uint32_t acquisition_start_tick = 0U;
static volatile uint32_t acquisition_end_tick = 0U;
static volatile uint32_t acquisition_time_ms = 0U;
static volatile uint32_t acquisition_period_ms = 0U;

static volatile uint32_t sensor_wait_count[VIBRATION_BUFFER_COUNT] = {0U};

#define SAMPLE_TEST_DURATION    10U

static volatile uint32_t total_samples_acquired = 0U;
static volatile uint32_t sampling_elapsed_ms = 0U;
static volatile uint32_t in_window_overrun_count = 0U;

static volatile uint32_t samples_in_interval = 0U;
static volatile uint32_t measured_interval_ms = 0U;
static volatile float actual_sampling_rate_hz = 0.0f;

static volatile uint32_t sample_count_log[SAMPLE_TEST_DURATION] = {0U};
static volatile uint32_t interval_time_log[SAMPLE_TEST_DURATION] = {0U};

static volatile uint32_t data_dump_count = 0U;
static volatile uint8_t sample_test_complete = 0U;

static VibrationStatus_t vibration_status;

static volatile uint32_t processing_start_tick = 0U;
static volatile uint32_t processing_end_tick = 0U;
static volatile uint32_t processing_time_ms = 0U;

static volatile uint32_t processing_cycle_id = 0U;
static volatile uint32_t processing_capture_timestamp = 0U;

static volatile uint32_t acq_to_proc_gap_ms = 0U;

static TemperatureStatus_t temperature_status;

static volatile uint32_t temperature_start_tick = 0U;
static volatile uint32_t temperature_end_tick = 0U;
static volatile uint32_t temperature_processing_time_ms = 0U;

static volatile uint32_t temperature_cycle_id = 0U;
static volatile uint32_t temperature_trigger_timestamp = 0U;

static volatile uint32_t acq_to_temp_gap_ms = 0U;

static MachineStatus_t machine_status = MACHINE_NORMAL;

static volatile uint32_t monitor_cycle_id = 0U;

static volatile uint32_t logger_sent_count = 0U;
static volatile uint32_t logger_dropped_count = 0U;

static volatile uint32_t logger_received_count = 0U;
static volatile uint32_t logger_cycle_id = 0U;

static volatile uint32_t logger_tx_count = 0U;
static volatile uint32_t logger_tx_error_count = 0U;
static volatile uint32_t logger_format_error_count = 0U;

static volatile uint32_t flash_write_error_count = 0U;


static volatile uint32_t system_monitor_start_tick = 0U;
static volatile uint32_t system_monitor_end_tick = 0U;
static volatile uint32_t system_monitor_processing_time_ms = 0U;

static volatile uint32_t system_logger_start_tick = 0U;
static volatile uint32_t system_logger_end_tick = 0U;
static volatile uint32_t system_logger_processing_time_ms = 0U;


void RTC_ReadTimestamp(RTC_Timestamp_t *timestamp);


/* Public function implementations ----------------------------------- */
void App_Queues_Init(void)
{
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
}


void App_Tasks_Init(void)
{
	BaseType_t task_creation_status;

	// Creation of Temperature Task
	task_creation_status = xTaskCreate(TemperatureTask, "TemperatureTask", 256, NULL, 3, &temperatureTaskHandle);
	configASSERT(task_creation_status == pdPASS);

	// Creation of acquisition task for vibration
	task_creation_status = xTaskCreate(VibrationAcqTask, "VibrationAcqTask", 256, NULL, 4, &vibrationAcqTaskHandle);
	configASSERT(task_creation_status == pdPASS);

	// Creation of RMS value calculation task for vibration
	task_creation_status = xTaskCreate(VibrationProcTask, "VibrationProcTask", 256, NULL, 3, &vibrationProcTaskHandle);
	configASSERT(task_creation_status == pdPASS);

	// Combined health monitoring task for end user notifications
	task_creation_status = xTaskCreate(SystemMonitorTask, "SystemMonitorTask", 256, NULL, 2, &systemMonitorTaskHandle);
	configASSERT(task_creation_status == pdPASS);

	// Combined system logging task for data visualization
	task_creation_status = xTaskCreate(SystemLoggerTask, "SystemLoggerTask", 512, NULL, 1, &systemloggerTaskHandle);
	configASSERT(task_creation_status == pdPASS);
}


/* Private task implementations -------------------------------------- */

static void TemperatureTask(void *arg)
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
	}
}


static void VibrationAcqTask(void *arg)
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

			  // Debug logs printing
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

			  // Debug logs printing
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


static void VibrationProcTask(void *arg)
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

static void SystemMonitorTask(void *arg)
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

        // Synchronize both sensor results if not happened
        while (vibration_result.cycle_id != temperature_result.cycle_id)
        {
        	// match the cycle id if there is a difference in both
            if (vibration_result.cycle_id < temperature_result.cycle_id)
            {
                xQueueReceive(vibration_result_queue, &vibration_result, portMAX_DELAY);
            }
            else
            {
            	xQueueReceive(temperature_result_queue, &temperature_result, portMAX_DELAY);
            }
        }
        system_monitor_start_tick = HAL_GetTick();
        // Update synchronized cycle ID
        monitor_cycle_id = vibration_result.cycle_id;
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
        	Heartbeat_Trigger();
		}

        // Refresh watch-dog after successful monitoring cycle
        Watchdog_Refresh();

        system_monitor_end_tick = HAL_GetTick();
        system_monitor_processing_time_ms = system_monitor_end_tick - system_monitor_start_tick;
    }
}


static void SystemLoggerTask(void *arg)
{
	LoggerData_t logger_data;               // Creates a local structure to receive the synchronized resul
	char tx_buffer[LOGGER_TX_BUFFER_SIZE];  // Creates a character buffer of 128 bytes
	int tx_length;
	uint8_t rx_data = 0;                    // Stores one byte received through USART2
	const char *status_message;             // status message for current reading
	const char logger_header[] =
	        "\r\n"
	        "===================================================================================\r\n"
	        "           MACHINE FAULT DETECTION SYSTEM\r\n"
	        "===================================================================================\r\n"
	        "TIMESTAMP            VELOCITY RMS (mm/s)     TEMPERATURE (C)\r\n     MACHINE STATUS\r\n"
	        "------------------------------------------------------------=======================\r\n";

	// Transmit header once during task startup */
	if (HAL_UART_Transmit(&huart2, (uint8_t *)logger_header, sizeof(logger_header) - 1, LOGGER_UART_TIMEOUT_MS) != HAL_OK)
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
				Flash_RequestDump();
			}
		}

		// Dump stored Flash records on request
		if (Flash_IsDumpRequested() == 1)
		{
		    Flash_DumpRecords();
		}

		// Receive data from System Monitor task
        if (xQueueReceive(logger_queue, &logger_data, portMAX_DELAY) == pdPASS)
        {
        	system_logger_start_tick = HAL_GetTick();
            logger_received_count++;
            // Debugging
            logger_cycle_id = logger_data.cycle_id;

            // Only store issue related data in the flash section
            if ((logger_data.machine_status == MACHINE_WARNING) || (logger_data.machine_status == MACHINE_CRITICAL))
			{
            	// Store records of issue related logs
            	if (Flash_StoreRecord(&logger_data) != HAL_OK)
				{
					flash_write_error_count = flash_write_error_count + 1U;
				}
			}

            // Determine machine status message
            switch (logger_data.machine_status)
            {
                case MACHINE_NORMAL:
                    status_message = "NORMAL";
                    break;

                case MACHINE_WARNING:
                    status_message = "[WARNING] Device giving WARNING signs !!!";
                    break;

                case MACHINE_CRITICAL:
                    status_message = "[CRITICAL] Hurry Help ! Device under critical situation";
                    break;

                default:
                    status_message = "UNKNOWN";
                    break;
            }

            // Format synchronized sensor measurements
			tx_length = snprintf(tx_buffer, sizeof(tx_buffer), "%04u-%02u-%02u %02u:%02u:%02u %20.2f %18.2f %s\r\n",
				2000U + (unsigned int)logger_data.rtc_timestamp.year,
				(unsigned int)logger_data.rtc_timestamp.month,
				(unsigned int)logger_data.rtc_timestamp.date,
				(unsigned int)logger_data.rtc_timestamp.hours,
				(unsigned int)logger_data.rtc_timestamp.minutes,
				(unsigned int)logger_data.rtc_timestamp.seconds,
				logger_data.velocity_rms_mmps,
				logger_data.temperature_c,
				status_message);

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

			 system_logger_end_tick = HAL_GetTick();

			 system_logger_processing_time_ms = system_logger_end_tick - system_logger_start_tick;
        }

    }
}
