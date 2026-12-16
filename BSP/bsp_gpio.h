#ifndef BSP_GPIO_H
#define BSP_GPIO_H

#include <stdbool.h>

typedef enum
{
    BSP_GPIO_ACCEL_CS,
    BSP_GPIO_LED_GREEN,
    BSP_GPIO_LED_ORANGE,
    BSP_GPIO_LED_RED

} BSP_GPIO_Pin_t;

void BSP_GPIO_Write(BSP_GPIO_Pin_t pin, bool state);

void BSP_GPIO_Toggle(BSP_GPIO_Pin_t pin);

#endif
