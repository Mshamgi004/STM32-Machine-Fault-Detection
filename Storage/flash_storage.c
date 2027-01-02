/* Includes ---------------------------------------------------------- */

#include "flash_storage.h"
#include <stdio.h>
#include <string.h>


/* External variables ------------------------------------------------ */
extern UART_HandleTypeDef huart2;


/* Private variables ------------------------------------------------- */
static uint32_t flash_write_address = FAULT_FLASH_START_ADDRESS;
static volatile uint32_t flash_record_count = 0U;
static volatile uint8_t flash_dump_request = 0U;

/**
 * @brief Scan internal Flash to identify the next available
 *        storage address and count occupied fault record slots.
 */
void Flash_Init(void)
{
    uint32_t byte_index;
    const uint8_t *flash_record_ptr;

    // Initialize Flash storage address and record count
    flash_write_address = FAULT_FLASH_START_ADDRESS;
    flash_record_count = 0;
    // Ensure sufficient space exists for a complete record
    while ((flash_write_address + sizeof(LoggerData_t) - 1U) <= FAULT_FLASH_END_ADDRESS)
    {
        // Point to the current Flash record
        flash_record_ptr = (const uint8_t *)flash_write_address;
        byte_index = 0;

        // Check whether the entire record is erased
        while (byte_index < sizeof(LoggerData_t))
        {
            if (flash_record_ptr[byte_index] != 0xFF)
            {
                break;  // Non-erased byte found
            }
            byte_index++;
        }

        // Stop scanning when an empty record slot is found
        if (byte_index == sizeof(LoggerData_t))
        {
            break;
        }

        // Update occupied record count
        flash_record_count++;
        // Advance to the next record
        flash_write_address += sizeof(LoggerData_t);
    }
}

HAL_StatusTypeDef Flash_StoreRecord(const LoggerData_t *record)
{
    uint32_t data;
    uint32_t index;
    const uint8_t *record_data;
    HAL_StatusTypeDef status;

    if (record == NULL)
    {
        return HAL_ERROR;
    }

    if (flash_write_address + sizeof(LoggerData_t) - 1U > FAULT_FLASH_END_ADDRESS)
    {
        return HAL_ERROR;
    }

    // Type-casting to byte pointer so to access the structure as a continuous sequence of raw byte
    record_data = (const uint8_t *)record;

    if (HAL_FLASH_Unlock() != HAL_OK)
    {
        return HAL_ERROR;
    }

    for (index = 0U; index < sizeof(LoggerData_t); index = index + 4U)
    {
    	// copies four bytes of our source structure into the local record_data variable.
        memcpy(&data, &record_data[index], sizeof(data));
    	// Assuming our structure size is 24 bytes, we require six Flash programming operations.
        status = HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, flash_write_address + index, data);

        if (status != HAL_OK)
        {
            HAL_FLASH_Lock();
            Flash_Init();
            return status;
        }
    }

    HAL_FLASH_Lock();

    // Update the next storage address
    flash_write_address = flash_write_address + sizeof(LoggerData_t);
    flash_record_count = flash_record_count + 1U;

    return HAL_OK;
}

void Flash_DumpRecords(void)
{
    static uint32_t index = 0U;
    const LoggerData_t *record;
    char tx_buffer[128];
    int tx_length;

    if (index >= flash_record_count)
    {
        index = 0U;
        flash_dump_request = 0U;
        return;
    }

    //  record pointer now points to the same Flash memory location where Flash_StoreRecord() previously saved the record.
    record = (const LoggerData_t *)(FAULT_FLASH_START_ADDRESS + index * sizeof(LoggerData_t));

    tx_length = snprintf(tx_buffer, sizeof(tx_buffer),
                         "FAULT,%04u-%02u-%02u %02u:%02u:%02u,"
                         "%.2f,%.2f,%u,%u,%u\r\n",
                         2000U + (unsigned int)record->rtc_timestamp.year,
                         (unsigned int)record->rtc_timestamp.month,
                         (unsigned int)record->rtc_timestamp.date,
                         (unsigned int)record->rtc_timestamp.hours,
                         (unsigned int)record->rtc_timestamp.minutes,
                         (unsigned int)record->rtc_timestamp.seconds,
                         record->velocity_rms_mmps,
                         record->temperature_c,
                         (unsigned int)record->vibration_status,
                         (unsigned int)record->temperature_status,
                         (unsigned int)record->machine_status);

    if ((tx_length > 0) && (tx_length < (int)sizeof(tx_buffer)))
    {
    	// Send fault records to the receiving Python Console from HOST
        if (HAL_UART_Transmit(&huart2, (uint8_t *)tx_buffer, (uint16_t)tx_length, 100U) == HAL_OK)
        {
            index = index + 1U;
        }
    }
}

uint8_t Flash_IsDumpRequested(void)
{
    return flash_dump_request;
}

void Flash_RequestDump(void)
{
    flash_dump_request = 1;
}
