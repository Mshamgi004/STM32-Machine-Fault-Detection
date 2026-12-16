#ifndef TEMPERATURE_H
#define TEMPERATURE_H

/* Temperature thresholds */

#define TEMPERATURE_ABNORMAL_THRESHOLD    35.0f
#define TEMPERATURE_CRITICAL_THRESHOLD    50.0f

/* Temperature classification */

typedef enum
{
    TEMPERATURE_NORMAL = 0,
    TEMPERATURE_ABNORMAL,
    TEMPERATURE_CRITICAL
} TemperatureStatus_t;

/* Public API */

TemperatureStatus_t Temperature_Classify(float temperature);

#endif
