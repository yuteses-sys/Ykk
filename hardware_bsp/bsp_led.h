#ifndef BSP_LED_H
#define BSP_LED_H

#include <stdbool.h>

typedef enum
{
    BSP_LED_RUN,
    BSP_LED_WARN,
    BSP_LED_FAULT,
    BSP_LED_COUNT
} BSP_LED_Id;

void BSP_LED_Set(BSP_LED_Id led, bool on);
void BSP_LED_Toggle(BSP_LED_Id led);

#endif
