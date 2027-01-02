/* Includes ---------------------------------------------------------- */

#include "system_services.h"
#include "main.h"

#include "FreeRTOS.h"
#include "task.h"
#include "timers.h"
#include <stdio.h>
#include <string.h>

/* External variables ------------------------------------------------ */
extern IWDG_HandleTypeDef hiwdg;
extern RTC_HandleTypeDef hrtc;
extern UART_HandleTypeDef huart2;

/* Private variables ------------------------------------------------- */
static TimerHandle_t system_heartbeat_timer = NULL;
/* Private watchdog diagnostic variables */
static volatile uint8_t watchdog_test_flag = 0U;
static volatile uint8_t watchdog_reset_detected = 0U;

static volatile uint32_t watchdog_refresh_count = 0U;
static volatile uint32_t watchdog_refresh_tick = 0U;
static volatile uint32_t watchdog_refresh_interval_ms = 0U;
static volatile uint8_t rtc_sync_entered = 0U;
static volatile HAL_StatusTypeDef rtc_sync_tx_status = HAL_ERROR;
static volatile HAL_StatusTypeDef rtc_sync_rx_status = HAL_ERROR;

/* Private function declarations ------------------------------------- */
static void Heartbeat_TimerCallback(TimerHandle_t xTimer);


/* Public function implementations ----------------------------------- */

/**
 * @brief Create a one-shot heartbeat software timer.
 */
void Heartbeat_Init(void)
{
    system_heartbeat_timer = xTimerCreate("HeartbeatTimer", pdMS_TO_TICKS(HEARTBEAT_PULSE_MS), pdFALSE, NULL, Heartbeat_TimerCallback);
    if (system_heartbeat_timer == NULL)
    {
        Error_Handler();
    }
}

/**
 * @brief Generate a heartbeat LED pulse.
 */
void Heartbeat_Trigger(void)
{
    /* Turn ON green LED */
    HAL_GPIO_WritePin(GPIOD, GPIO_PIN_12, GPIO_PIN_SET);
    /* Start or restart the heartbeat timer */
    if (xTimerReset(system_heartbeat_timer, 0U) != pdPASS)
    {
        /* Turn OFF green LED if timer reset fails */
        HAL_GPIO_WritePin(GPIOD, GPIO_PIN_12, GPIO_PIN_RESET);
    }
}


/* Private function implementations ---------------------------------- */

/**
 * @brief Turn OFF the heartbeat LED upon timer expiration.
 */
static void Heartbeat_TimerCallback(TimerHandle_t xTimer)
{
    (void)xTimer;
    HAL_GPIO_WritePin(GPIOD, GPIO_PIN_12, GPIO_PIN_RESET);
}


/**
 * @brief Identify whether an independent watchdog reset occurred.
 */
void Watchdog_CheckResetCause(void)
{
    if (__HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST) != RESET)
    {
        watchdog_reset_detected = 1U;
    }
    /* Clear reset flags after recording the reset cause */
    __HAL_RCC_CLEAR_RESET_FLAGS();
}


void Watchdog_Refresh(void)
{
    if (watchdog_test_flag == 0U)
    {
        if (HAL_IWDG_Refresh(&hiwdg) == HAL_OK)
        {
            uint32_t current_tick = HAL_GetTick();

            if (watchdog_refresh_count > 0U)
            {
                watchdog_refresh_interval_ms = current_tick - watchdog_refresh_tick;
            }
            watchdog_refresh_tick = current_tick;
            watchdog_refresh_count++;
        }
        else
        {
            Error_Handler();
        }
    }
}


void RTC_ReadTimestamp(RTC_Timestamp_t *timestamp)
{
    RTC_TimeTypeDef rtc_time = {0};
    RTC_DateTypeDef rtc_date = {0};

    if (timestamp == NULL)
    {
        Error_Handler();
    }

    if (HAL_RTC_GetTime(&hrtc, &rtc_time, RTC_FORMAT_BIN) != HAL_OK)
    {
        Error_Handler();
    }

    if (HAL_RTC_GetDate(&hrtc, &rtc_date, RTC_FORMAT_BIN) != HAL_OK)
    {
        Error_Handler();
    }

    timestamp->hours   = rtc_time.Hours;
    timestamp->minutes = rtc_time.Minutes;
    timestamp->seconds = rtc_time.Seconds;
    timestamp->date    = rtc_date.Date;
    timestamp->month   = rtc_date.Month;
    timestamp->year    = rtc_date.Year;
}

void RTC_SyncFromUART(void)
{
    RTC_TimeTypeDef rtc_time = {0};
    RTC_DateTypeDef rtc_date = {0};

    char rx_buffer[25] = {0};

    unsigned int year, month, day;
    unsigned int hour, minute, second, weekday;

    const char ready_message[] = "RTC_READY\r\n";
    const char *response = "RTC_SYNC_ERROR\r\n";

    HAL_StatusTypeDef rx_status;

    // Confirm API execution
    rtc_sync_entered = 1U;

    // Temporary startup delay for UART debugging
    HAL_Delay(1000U);

    // Inform Python that STM32 is ready
    rtc_sync_tx_status = HAL_UART_Transmit(&huart2, (uint8_t *)ready_message, sizeof(ready_message) - 1U, LOGGER_UART_TIMEOUT_MS);

    // Receive timestamp from Python
    rx_status = HAL_UART_Receive(&huart2, (uint8_t *)rx_buffer, 24U, RTC_SYNC_TIMEOUT_MS);

    // Record UART reception status
    rtc_sync_rx_status = rx_status;

    if (rx_status == HAL_TIMEOUT)
    {
        response = "RTC_SYNC_TIMEOUT\r\n";
    }
    else if (rx_status == HAL_OK)
    {
        // Extract date and time from received UART data
        if ((rx_buffer[23] == '\n') && (sscanf(rx_buffer, "T,%4u-%2u-%2u,%2u:%2u:%2u,%1u", &year, &month, &day, &hour, &minute, &second, &weekday) == 7))
        {
            // Validate date and time parameters
            if ((year >= 2000U) && (year <= 2099U) &&
                (month >= 1U) && (month <= 12U) &&
                (day >= 1U) && (day <= 31U) &&
                (hour <= 23U) &&
                (minute <= 59U) &&
                (second <= 59U) &&
                (weekday >= 1U) && (weekday <= 7U))
            {
                // Configure RTC time
                rtc_time.Hours = (uint8_t)hour;
                rtc_time.Minutes = (uint8_t)minute;
                rtc_time.Seconds = (uint8_t)second;

                rtc_time.DayLightSaving = RTC_DAYLIGHTSAVING_NONE;
                rtc_time.StoreOperation = RTC_STOREOPERATION_RESET;

                // Configure RTC date
                rtc_date.Year = (uint8_t)(year - 2000U);
                rtc_date.Month = (uint8_t)month;
                rtc_date.Date = (uint8_t)day;
                rtc_date.WeekDay = (uint8_t)weekday;

                // Update RTC hardware
                if ((HAL_RTC_SetTime(&hrtc, &rtc_time, RTC_FORMAT_BIN) == HAL_OK) && (HAL_RTC_SetDate(&hrtc, &rtc_date, RTC_FORMAT_BIN) == HAL_OK))
                {
                    response = "RTC_SYNC_OK\r\n";
                }
            }
        }
    }

    // Notify host about synchronization result
    HAL_UART_Transmit(&huart2, (uint8_t *)response, (uint16_t)strlen(response), LOGGER_UART_TIMEOUT_MS);
}
