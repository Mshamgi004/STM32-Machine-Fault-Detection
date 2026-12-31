/* Includes ---------------------------------------------------------- */

#include "system_services.h"
#include "main.h"

#include "FreeRTOS.h"
#include "task.h"
#include "timers.h"


/* External variables ------------------------------------------------ */
extern IWDG_HandleTypeDef hiwdg;
extern RTC_HandleTypeDef hrtc;

/* Private variables ------------------------------------------------- */
static TimerHandle_t system_heartbeat_timer = NULL;
/* Private watchdog diagnostic variables */
static volatile uint8_t watchdog_test_flag = 0U;
static volatile uint8_t watchdog_reset_detected = 0U;

static volatile uint32_t watchdog_refresh_count = 0U;
static volatile uint32_t watchdog_refresh_tick = 0U;
static volatile uint32_t watchdog_refresh_interval_ms = 0U;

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
                watchdog_refresh_interval_ms =
                    current_tick - watchdog_refresh_tick;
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
