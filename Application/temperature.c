#include "temperature.h"

// Temperature status mapping based on conditional cases
TemperatureStatus_t Temperature_Classify(float temperature)
{
    if (temperature >= TEMPERATURE_CRITICAL_THRESHOLD)
    {
        return TEMPERATURE_CRITICAL;
    }
    else if (temperature >= TEMPERATURE_WARNING_THRESHOLD)
    {
        return TEMPERATURE_WARNING;
    }
    else
    {
        return TEMPERATURE_NORMAL;
    }
}
