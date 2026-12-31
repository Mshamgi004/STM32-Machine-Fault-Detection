#ifndef FLASH_STORAGE_H
#define FLASH_STORAGE_H

#include <stdint.h>
#include "main.h"
#include "app_config.h"

/* Flash storage initialization */
void Flash_Init(void);

/* Store fault record in internal Flash */
HAL_StatusTypeDef Flash_StoreRecord(const LoggerData_t *record);

/* Retrieve stored fault records over UART */
void Flash_DumpRecords(void);

/* Request fault history retrieval */
void Flash_RequestDump(void);

/* Check whether a Flash dump is pending */
uint8_t Flash_IsDumpRequested(void);

#endif /* FLASH_STORAGE_H */
