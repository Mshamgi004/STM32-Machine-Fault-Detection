#include "bsp_gpio.h"
#include "stm32f4xx_hal.h"

static GPIO_TypeDef * const gpio_ports[] =
{
    [BSP_GPIO_ACCEL_CS]   = GPIOE,
    [BSP_GPIO_LED_GREEN]  = GPIOD,
    [BSP_GPIO_LED_ORANGE] = GPIOD,
    [BSP_GPIO_LED_RED]    = GPIOD
};

static const uint16_t gpio_pins[] =
{
    [BSP_GPIO_ACCEL_CS]   = GPIO_PIN_3,
    [BSP_GPIO_LED_GREEN]  = GPIO_PIN_12,
    [BSP_GPIO_LED_ORANGE] = GPIO_PIN_13,
    [BSP_GPIO_LED_RED]    = GPIO_PIN_14
};

void BSP_GPIO_Write(BSP_GPIO_Pin_t pin, bool state)
{
    HAL_GPIO_WritePin(gpio_ports[pin],
                      gpio_pins[pin],
                      state ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void BSP_GPIO_Toggle(BSP_GPIO_Pin_t pin)
{
    HAL_GPIO_TogglePin(gpio_ports[pin],
                       gpio_pins[pin]);
}
