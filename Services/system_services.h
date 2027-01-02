#ifndef SYSTEM_SERVICES_H
#define SYSTEM_SERVICES_H

#include <stdint.h>
#include "app_config.h"

/* Heartbeat services */

void Heartbeat_Init(void);
void Heartbeat_Trigger(void);

/* Watchdog services */
void Watchdog_CheckResetCause(void);
void Watchdog_Refresh(void);

/* RTC services */
void RTC_ReadTimestamp(RTC_Timestamp_t *timestamp);
void RTC_SyncFromUART(void);
#endif /* SYSTEM_SERVICES_H */
