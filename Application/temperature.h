#ifndef TEMPERATURE_H
#define TEMPERATURE_H

#include <stdint.h>
/* Temperature thresholds */

#define TEMPERATURE_ABNORMAL_THRESHOLD    35.0f
#define TEMPERATURE_CRITICAL_THRESHOLD    50.0f
#define TEMPERATURE_TASK_PERIOD_MS    	  1000U

/* Temperature classification */

typedef enum
{
    TEMPERATURE_NORMAL = 0,
    TEMPERATURE_ABNORMAL,
    TEMPERATURE_CRITICAL
} TemperatureStatus_t;


typedef struct
{
    uint32_t cycle_id;
    uint32_t timestamp_ms;
    float temperature_c;
    TemperatureStatus_t status;
} TemperatureData_t;


/* Public API */
TemperatureStatus_t Temperature_Classify(float temperature);

#endif
