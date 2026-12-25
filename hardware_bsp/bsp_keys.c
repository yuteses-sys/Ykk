#include "bsp_keys.h"
#include "main.h"

#include <stdbool.h>

#define KEY_DEBOUNCE_MS 20U
#define KEY_ENCODER_HOLD_MS 600U

static const struct
{
    GPIO_TypeDef *port;
    uint16_t pin;
    uint8_t event;
} keys[] =
{
    {KEY_FUNC_GPIO_Port, KEY_FUNC_Pin, BSP_KEY_FUNC},
    {EC11_KEY_GPIO_Port, EC11_KEY_Pin, BSP_KEY_ENCODER},
    {KEY_1_GPIO_Port, KEY_1_Pin, BSP_KEY_1},
    {KEY_2_GPIO_Port, KEY_2_Pin, BSP_KEY_2}
};

#define KEY_COUNT (sizeof(keys) / sizeof(keys[0]))

static struct
{
    GPIO_PinState candidate;
    GPIO_PinState stable;
    uint32_t changed_at;
} key_states[KEY_COUNT];

static bool encoder_pressed;
static uint32_t encoder_pressed_at;

void BSP_Keys_Init(void)
{
    const uint32_t now = HAL_GetTick();
    uint8_t index;

    encoder_pressed = false;
    for (index = 0U; index < KEY_COUNT; index++)
    {
        key_states[index].stable = HAL_GPIO_ReadPin(keys[index].port, keys[index].pin);
        key_states[index].candidate = key_states[index].stable;
        key_states[index].changed_at = now;
    }
}

uint8_t BSP_Keys_Poll(void)
{
    const uint32_t now = HAL_GetTick();
    uint8_t events = 0U;
    uint8_t index;

    for (index = 0U; index < KEY_COUNT; index++)
    {
        const GPIO_PinState level = HAL_GPIO_ReadPin(keys[index].port, keys[index].pin);
        const bool encoder = keys[index].event == BSP_KEY_ENCODER;
        if (level != key_states[index].candidate)
        {
            key_states[index].candidate = level;
            key_states[index].changed_at = now;
        }
        else if (level != key_states[index].stable &&
                 (uint32_t)(now - key_states[index].changed_at) >= KEY_DEBOUNCE_MS)
        {
            key_states[index].stable = level;
            if (encoder && level == GPIO_PIN_RESET)
            {
                encoder_pressed = true;
                encoder_pressed_at = key_states[index].changed_at;
            }
            else if (encoder && encoder_pressed)
            {
                const uint32_t duration = key_states[index].changed_at - encoder_pressed_at;
                const uint8_t event = duration >= KEY_ENCODER_HOLD_MS ? BSP_KEY_ENCODER_HOLD : BSP_KEY_ENCODER;
                events = (uint8_t)(events | event);
                encoder_pressed = false;
            }
            else if (!encoder && level == GPIO_PIN_RESET)
            {
                events |= keys[index].event;
            }
        }
        if (encoder && encoder_pressed && level == GPIO_PIN_RESET &&
            now - encoder_pressed_at >= KEY_ENCODER_HOLD_MS)
        {
            events |= BSP_KEY_ENCODER_HOLD;
            encoder_pressed = false;
        }
    }
    return events;
}
