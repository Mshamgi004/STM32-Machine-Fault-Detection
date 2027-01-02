#ifndef APP_CONFIG_H
#define APP_CONFIG_H


typedef struct
{
    uint8_t hours;
    uint8_t minutes;
    uint8_t seconds;
    uint8_t date;
    uint8_t month;
    uint8_t year;
} RTC_Timestamp_t;


/* Vibration acquisition configuration */
#define NUM_SAMPLES                     400U     // ODR selection for sampling rate
#define LIS3DSH_DATA_READY_TIMEOUT      100U     // wait time for each sample being ready

/* Temperature thresholds (Celsius) */

#define TEMPERATURE_WARNING_THRESHOLD   35.0f    // Temperature threshold set for abnormal condition
#define TEMPERATURE_CRITICAL_THRESHOLD  50.0f    // Temperature threshold set for abnormal condition

#define SENSOR_RESULT_QUEUE_LENGTH    	2        // Length of queue to share the combined data

#define HEARTBEAT_PULSE_MS         		100      // Heartbeat LED ON duration
#define ACQUISITION_DEADLINE_MS    		1000     // Maximum acceptable time to collect 400 samples

#define RTC_INIT_MAGIC  				0x32F4

#define LOGGER_QUEUE_LENGTH    			5

#define LOGGER_TX_BUFFER_SIZE    		128
#define LOGGER_UART_TIMEOUT_MS   		100

/* Fault storage configuration */

#define FAULT_FLASH_START_ADDRESS    0x080E0000U
#define FAULT_FLASH_END_ADDRESS      0x080FFFFFU
#define FAULT_FLASH_SECTOR           FLASH_SECTOR_11
#define RTC_SYNC_TIMEOUT_MS     	 5000
#define FAULT_FLASH_SIZE \
    (FAULT_FLASH_END_ADDRESS - FAULT_FLASH_START_ADDRESS + 1U)

/* Structure to hold synchronized sensor measurements */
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


#endif
