/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : lis3dsh.c
  * @brief          : lis3dsh sensor code
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include <math.h>

/* USER CODE BEGIN Includes */
#include "ntc.h"
/* USER CODE END Includes */

extern ADC_HandleTypeDef hadc1;

/* NTC variables */

volatile uint32_t adc_raw_value = 0;
volatile float ntc_resistance = 0.0f;
volatile float ntc_temperature_celsius = 0.0f;


// Read directly NTC thermistor ADC value
void NTC_ReadADC(void)
{
    // Start ADC conversion
    if (HAL_ADC_Start(&hadc1) != HAL_OK)
    {
        Error_Handler();
    }

    // Wait for conversion completion
    if (HAL_ADC_PollForConversion(&hadc1, NTC_ADC_TIMEOUT) != HAL_OK)
    {
        HAL_ADC_Stop(&hadc1);
        Error_Handler();
    }

    // Read the converted ADC value
    adc_raw_value = HAL_ADC_GetValue(&hadc1);

    // Stop ADC
    if (HAL_ADC_Stop(&hadc1) != HAL_OK)
    {
        Error_Handler();
    }
}


// Calculate NTC resistance in ohms from the raw ADC count using voltage divider equation
void NTC_CalculateResistance(void)
{
    if ((adc_raw_value == 0U) || (adc_raw_value >= NTC_ADC_MAX_COUNT))
    {
        Error_Handler();
        return;

    }

    ntc_resistance = (NTC_FIXED_RESISTANCE * (float)adc_raw_value) /
                     (NTC_ADC_COUNTS - adc_raw_value);
}


// Calculate temperature from Beta equation after grabbing NTC resistance
void NTC_CalculateTemperature(void)
{
    float resistance_ratio;
    float log_value;
    float inverse_temperature;
    float temperature_kelvin;

    // Calculate resistance ratio (R/R0)
    resistance_ratio = ntc_resistance / NTC_FIXED_RESISTANCE;

    // Calculate natural logarithm of resistance ratio
    log_value = logf(resistance_ratio);

    // Calculate reciprocal temperature using Beta equation
    inverse_temperature = (1.0f / NTC_REFERENCE_TEMP_K) + (log_value / NTC_BETA_CONSTANT);

    // Validate reciprocal temperature
    if (inverse_temperature <= 0.0f)
    {
        Error_Handler();
        return;
    }
    // Calculate absolute temperature in Kelvin
    temperature_kelvin = 1.0f / inverse_temperature;

    // Convert Kelvin to Celsius
    ntc_temperature_celsius = temperature_kelvin - NTC_KELVIN_OFFSET;
}
