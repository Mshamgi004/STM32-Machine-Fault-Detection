#ifndef LIS3DSH_H
#define LIS3DSH_H

#include <stdint.h>

/* LIS3DSH register definitions */
#define LIS3DSH_WHO_AM_I_REG         0x0F                      // WHO_AM_I register default address
#define LIS3DSH_EXPECTED_ID          0x3F                      // WHO_AM_I register default value
#define LIS3DSH_READ                 0x80                      // Setting Bit 7 to 1 for reading

#define LIS3DSH_CTRL_REG4            0x20                      // CTRL_REG4 register default address
#define LIS3DSH_CTRL_REG4_VALUE      0x7F                      // CTRL_REG4 value 400 Hz, BDU=1, XYZ enabled

#define LIS3DSH_OUT_X_L              0x28                      // x axis lower bit address

#define LIS3DSH_CTRL_REG5            0x24                      // CTRL_REG5 register default address
#define LIS3DSH_FSCALE_MASK          (0x07 << 3)               // Applying FSCALE to set +-2g

#define LIS3DSH_CTRL_REG6            0x25                      // CTRL_REG6 register default address
#define LIS3DSH_ADD_INC              (1 << 4)                  // Setting 4th bit to 1 for ADC_INC

#define LIS3DSH_STATUS_REG           0x27                      // Default status register address
#define LIS3DSH_ZYXDA                (1 << 3)                  // Setting 3rd bit to 1 to enable ZYXDA (gives 0x08)

#define LIS3DSH_SENSITIVITY_2G       0.00006f                  // Configured for a full-scale measurement range of +-2g.
#define LIS3DSH_ZYXOR  			     0x80U                     // data overrun delay

// Structure to hold XYZ acceleration values
typedef struct
{
    int16_t x_axis_val;
    int16_t y_axis_val;
    int16_t z_axis_val;
} AccelSampleVal_t;

// Public function declarations
void LIS3DSH_Init(void);
uint8_t LIS3DSH_ReadRegister(uint8_t reg);
void LIS3DSH_WriteRegister(uint8_t reg, uint8_t data);
void LIS3DSH_ReadXYZ(AccelSampleVal_t *sample_val);

#endif
