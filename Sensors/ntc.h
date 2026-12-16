#ifndef NTC_H
#define NTC_H

#include <stdint.h>

/* NTC configuration */

#define NTC_ADC_TIMEOUT         10
#define NTC_FIXED_RESISTANCE    10000.0f
#define NTC_ADC_BITS            12U
#define NTC_ADC_COUNTS          (1U << NTC_ADC_BITS)
#define NTC_ADC_MAX_COUNT       (NTC_ADC_COUNTS - 1U)

#define NTC_BETA_CONSTANT       3950.0f
#define NTC_REFERENCE_TEMP_K    298.15f
#define NTC_KELVIN_OFFSET       273.15f

/* NTC variables */

extern volatile uint32_t adc_raw_value;
extern volatile float ntc_resistance;
extern volatile float ntc_temperature_celsius;

/* Public function declarations */

void NTC_ReadADC(void);
void NTC_CalculateResistance(void);
void NTC_CalculateTemperature(void);

#endif
