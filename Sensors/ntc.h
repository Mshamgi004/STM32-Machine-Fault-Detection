#ifndef NTC_H
#define NTC_H

#include <stdint.h>

/* NTC configuration */

#define NTC_ADC_TIMEOUT         10                             // timeout for ADC timeout
#define NTC_FIXED_RESISTANCE    10000.0f                       // 10 k ohm resitor value
#define NTC_ADC_BITS            12U                            // 12 bit resolution set for ADC
#define NTC_ADC_COUNTS          (1U << NTC_ADC_BITS)           // Total of 4096
#define NTC_ADC_MAX_COUNT       (NTC_ADC_COUNTS - 1U)          // maximum count is 4095

#define NTC_BETA_CONSTANT       3950.0f                        // B constant value
#define NTC_REFERENCE_TEMP_K    298.15f                        // TK value Tc = Tk + 273.15
#define NTC_KELVIN_OFFSET       273.15f                        // Kelvin offset

/* NTC variables */

extern volatile uint32_t adc_raw_value;
extern volatile float ntc_resistance;
extern volatile float ntc_temperature_celsius;

/* Public function declarations */

void NTC_ReadADC(void);
void NTC_CalculateResistance(void);
void NTC_CalculateTemperature(void);

#endif
