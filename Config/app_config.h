#ifndef APP_CONFIG_H
#define APP_CONFIG_H

/* Vibration acquisition configuration */

#define NUM_SAMPLES                     400U     // ODR selection for sampling rate
#define LIS3DSH_DATA_READY_TIMEOUT      100U     // wait time for each sample being ready

/* Vibration thresholds (g) */

#define VIBRATION_ABNORMAL_THRESHOLD    0.1f     // Vibration threshold set for abnormal condition
#define VIBRATION_CRITICAL_THRESHOLD    0.8f     // Vibration threshold set for critical condition

/* Temperature thresholds (Celsius) */

#define TEMPERATURE_ABNORMAL_THRESHOLD  35.0f    // Temperature threshold set for abnormal condition
#define TEMPERATURE_CRITICAL_THRESHOLD  50.0f    // Temperature threshold set for abnormal condition

#define SENSOR_RESULT_QUEUE_LENGTH    	2        // Length of queue to share the combined data

#define HEARTBEAT_PULSE_MS         		100
#define ACQUISITION_DEADLINE_MS    		1000

#endif
