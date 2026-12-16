#include "temperature.h"

// Temperature status mapping based on conditional cases

TemperatureStatus_t Temperature_Classify(float temperature)
{
    if (temperature >= TEMPERATURE_CRITICAL_THRESHOLD)
    {
        return TEMPERATURE_CRITICAL;
    }
    else if (temperature >= TEMPERATURE_ABNORMAL_THRESHOLD)
    {
        return TEMPERATURE_ABNORMAL;
    }
    else
    {
        return TEMPERATURE_NORMAL;
    }
}
