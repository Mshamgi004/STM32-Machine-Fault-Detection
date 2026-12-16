#include "bsp_spi.h"
#include "stm32f4xx_hal.h"

extern SPI_HandleTypeDef hspi1;

static BSP_SPI_Status_t BSP_SPI_GetStatus(HAL_StatusTypeDef status)
{
    switch (status)
    {
        case HAL_OK:
            return BSP_SPI_OK;

        case HAL_BUSY:
            return BSP_SPI_BUSY;

        case HAL_TIMEOUT:
            return BSP_SPI_TIMEOUT;

        case HAL_ERROR:
        default:
            return BSP_SPI_ERROR;
    }
}

BSP_SPI_Status_t BSP_SPI_Transmit(uint8_t *data,
                                 uint16_t size,
                                 uint32_t timeout)
{
    return BSP_SPI_GetStatus(
        HAL_SPI_Transmit(&hspi1, data, size, timeout));
}

BSP_SPI_Status_t BSP_SPI_Receive(uint8_t *data,
                                uint16_t size,
                                uint32_t timeout)
{
    return BSP_SPI_GetStatus(
        HAL_SPI_Receive(&hspi1, data, size, timeout));
}

BSP_SPI_Status_t BSP_SPI_TransmitReceive(uint8_t *tx_data,
                                        uint8_t *rx_data,
                                        uint16_t size,
                                        uint32_t timeout)
{
    return BSP_SPI_GetStatus(
        HAL_SPI_TransmitReceive(&hspi1, tx_data,
                               rx_data, size, timeout));
}
