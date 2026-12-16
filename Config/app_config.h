#ifndef APP_CONFIG_H
#define APP_CONFIG_H

/* Vibration acquisition configuration */

#define NUM_SAMPLES                     400U     // ODR selection for sampling rate
#define LIS3DSH_DATA_READY_TIMEOUT      100U

/* Vibration thresholds (g) */

#define VIBRATION_ABNORMAL_THRESHOLD    0.1f
#define VIBRATION_CRITICAL_THRESHOLD    0.8f

/* Temperature thresholds (Celsius) */

#define TEMPERATURE_ABNORMAL_THRESHOLD  35.0f
#define TEMPERATURE_CRITICAL_THRESHOLD  50.0f

#endif
