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
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "lis3dsh.h"
/* USER CODE END Includes */

extern SPI_HandleTypeDef hspi1;

// TODO: Fine tune Timeout and remove using HAL_MAX_DELAY
// Read the register value of 0x0F (WHO_AM_I) register (ID)
uint8_t LIS3DSH_ReadRegister(uint8_t reg)
{
    uint8_t spi_txData = (uint8_t)(reg | LIS3DSH_READ);               // spi_tx data output = 0x8F (0x0F | 0x80)
    uint8_t spi_rxData = 0;

 	HAL_GPIO_WritePin(LIS3DSH_CS_GPIO_Port, LIS3DSH_CS_Pin, GPIO_PIN_RESET);     // set PE3 pin to LOW

    HAL_SPI_Transmit(&hspi1, &spi_txData, 1, HAL_MAX_DELAY);            // slave receives (0x8F)

    HAL_SPI_Receive(&hspi1, &spi_rxData, 1, HAL_MAX_DELAY);             // master receives (0x3F) which is WHO_AM_I register default value

    HAL_GPIO_WritePin(LIS3DSH_CS_GPIO_Port, LIS3DSH_CS_Pin, GPIO_PIN_SET);       // set PE3 pin to HIGH

    return spi_rxData;                                                 // master returns (0x3F)
}

// Write the register of CTRL_REG4 which has the operation of x,y,z axis
void LIS3DSH_WriteRegister(uint8_t reg, uint8_t data)
{
    uint8_t spi_txData[2];

    spi_txData[0] = (uint8_t)(reg & 0x7F);                         // spi_tx data output = 0x20  (0x20 & 0x7F) (0x7f used for write operation)
    spi_txData[1] = data;                               // data = 0x7F (LIS3DSH_CTRL_REG4_VALUE)

    HAL_GPIO_WritePin(LIS3DSH_CS_GPIO_Port, LIS3DSH_CS_Pin, GPIO_PIN_RESET);    // set PE3 pin to LOW

    HAL_SPI_Transmit(&hspi1, spi_txData, 2, HAL_MAX_DELAY);     // spi_txData = [0x20, 0x7F] ; 0x20 command_byte , 0x7F data_byte

    HAL_GPIO_WritePin(LIS3DSH_CS_GPIO_Port, LIS3DSH_CS_Pin, GPIO_PIN_SET);      // set PE3 pin to HIGH
}

// Read the LIS3DSH x,y,z axis sensor values
void LIS3DSH_ReadXYZ(AccelSampleVal_t *sample_val)
{
    uint8_t spi_tx_data[7] = {0};
    uint8_t spi_rx_data[7] = {0};

    spi_tx_data[0] = (uint8_t)(LIS3DSH_OUT_X_L | LIS3DSH_READ);      // Read command: 0x28 | 0x80 = 0xA8.

    HAL_GPIO_WritePin(LIS3DSH_CS_GPIO_Port, LIS3DSH_CS_Pin, GPIO_PIN_RESET);      // set PE3 pin to LOW

    HAL_SPI_TransmitReceive(&hspi1, spi_tx_data, spi_rx_data, 7, HAL_MAX_DELAY);   // send and receive data simultaneously

    HAL_GPIO_WritePin(LIS3DSH_CS_GPIO_Port, LIS3DSH_CS_Pin, GPIO_PIN_SET);       // set PE3 pin to HIGH

    // Convert the raw SPI response into actual signed X, Y and Z acceleration values and
    // fill the structure with respective x,y,z values by combining both Higher bit [7:0] and lower bit [15:8] data
    sample_val->x_axis_val = (int16_t)(((uint16_t)spi_rx_data[2] << 8) | spi_rx_data[1]);
    sample_val->y_axis_val = (int16_t)(((uint16_t)spi_rx_data[4] << 8) | spi_rx_data[3]);
    sample_val->z_axis_val = (int16_t)(((uint16_t)spi_rx_data[6] << 8) | spi_rx_data[5]);
}

/* Initialize LIS3DSH accelerometer */

void LIS3DSH_Init(void)
{
    uint8_t ctrl_reg5_value = 0;
    uint8_t ctrl_reg6_value = 0;

     // Identify the accelerometer sensor (0x3F) and configure CTRL_REG4 for calculating acceleration
     LIS3DSH_ReadRegister(LIS3DSH_WHO_AM_I_REG);
     LIS3DSH_WriteRegister(LIS3DSH_CTRL_REG4, LIS3DSH_CTRL_REG4_VALUE);

     // Configure acceleration range for +-2G
     ctrl_reg5_value = LIS3DSH_ReadRegister(LIS3DSH_CTRL_REG5);
     ctrl_reg5_value = ctrl_reg5_value & (~LIS3DSH_FSCALE_MASK);
     LIS3DSH_WriteRegister(LIS3DSH_CTRL_REG5, ctrl_reg5_value);

     /* Enable automatic address increment */
     ctrl_reg6_value = LIS3DSH_ReadRegister(LIS3DSH_CTRL_REG6);
     ctrl_reg6_value = ctrl_reg6_value|LIS3DSH_ADD_INC;
     LIS3DSH_WriteRegister(LIS3DSH_CTRL_REG6, ctrl_reg6_value);

//     /* Read back configuration registers */
//     ctrl_reg4_value = LIS3DSH_ReadRegister(LIS3DSH_CTRL_REG4);
//     ctrl_reg5_value = LIS3DSH_ReadRegister(LIS3DSH_CTRL_REG5);
//     ctrl_reg6_value = LIS3DSH_ReadRegister(LIS3DSH_CTRL_REG6);
}
