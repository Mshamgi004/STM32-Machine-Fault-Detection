#ifndef BSP_SPI_H
#define BSP_SPI_H

#include <stdint.h>

typedef enum
{
    BSP_SPI_OK = 0,
    BSP_SPI_ERROR,
    BSP_SPI_BUSY,
    BSP_SPI_TIMEOUT

} BSP_SPI_Status_t;

BSP_SPI_Status_t BSP_SPI_Transmit(uint8_t *data,
                                 uint16_t size,
                                 uint32_t timeout);

BSP_SPI_Status_t BSP_SPI_Receive(uint8_t *data,
                                uint16_t size,
                                uint32_t timeout);

BSP_SPI_Status_t BSP_SPI_TransmitReceive(uint8_t *tx_data,
                                        uint8_t *rx_data,
                                        uint16_t size,
                                        uint32_t timeout);

#endif
