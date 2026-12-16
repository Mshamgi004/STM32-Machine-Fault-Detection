#ifndef MACHINE_HEALTH_H
#define MACHINE_HEALTH_H

#include "vibration.h"
#include "temperature.h"

/* Overall machine health status */

typedef enum
{
    MACHINE_NORMAL = 0,
    MACHINE_ABNORMAL,
    MACHINE_CRITICAL
} MachineStatus_t;

/* Public APIs */

MachineStatus_t Machine_Classify(VibrationStatus_t vibration, TemperatureStatus_t temperature);

void Machine_UpdateLED(MachineStatus_t status);

#endif
