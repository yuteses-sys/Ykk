#include "bsp_led.h"
#include "main.h"

static const struct
{
    GPIO_TypeDef *port;
    uint16_t pin;
} leds[BSP_LED_COUNT] =
{
    {LED_RUN_GPIO_Port, LED_RUN_Pin},
    {LED_WARN_GPIO_Port, LED_WARN_Pin},
    {LED_FAULT_GPIO_Port, LED_FAULT_Pin}
};

void BSP_LED_Set(BSP_LED_Id led, bool on)
{
    if ((unsigned int)led < BSP_LED_COUNT)
    {
        HAL_GPIO_WritePin(leds[led].port, leds[led].pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
    }
}

void BSP_LED_Toggle(BSP_LED_Id led)
{
    if ((unsigned int)led < BSP_LED_COUNT)
    {
        HAL_GPIO_TogglePin(leds[led].port, leds[led].pin);
    }
}
