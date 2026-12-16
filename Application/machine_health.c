#include "machine_health.h"
#include "main.h"

// Determine overall machine condition based on sensor status

MachineStatus_t Machine_Classify(VibrationStatus_t vibration, TemperatureStatus_t temperature)
{
    if ((vibration == VIBRATION_CRITICAL) || (temperature == TEMPERATURE_CRITICAL))
    {
        return MACHINE_CRITICAL;
    }
    else if ((vibration == VIBRATION_ABNORMAL) || (temperature == TEMPERATURE_ABNORMAL))
    {
        return MACHINE_ABNORMAL;
    }
    else
    {
        return MACHINE_NORMAL;
    }
}


// Update LED based on overall machine condition

void Machine_UpdateLED(MachineStatus_t status)
{
    switch (status)
    {
        case MACHINE_NORMAL:
            HAL_GPIO_WritePin(GPIOD, GPIO_PIN_13, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(GPIOD, GPIO_PIN_14, GPIO_PIN_RESET);
            break;
        case MACHINE_ABNORMAL:
            HAL_GPIO_WritePin(GPIOD, GPIO_PIN_13, GPIO_PIN_SET);
            HAL_GPIO_WritePin(GPIOD, GPIO_PIN_14, GPIO_PIN_RESET);
            break;
        case MACHINE_CRITICAL:
            HAL_GPIO_WritePin(GPIOD, GPIO_PIN_13, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(GPIOD, GPIO_PIN_14, GPIO_PIN_SET);
            break;

        default:
            break;
    }
}
