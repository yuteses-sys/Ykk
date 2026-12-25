#include "bsp_buzzer.h"
#include "main.h"

#define BUZZER_ALARM_ON_MS   200U
#define BUZZER_ALARM_OFF_MS  300U

static BSP_BuzzerMode mode;
static uint32_t phase_started_at;
static uint32_t tone_duration;
static bool ready;
static bool is_muted;
static bool is_sounding;

static void Buzzer_WriteOutput(bool sound_on)
{
    HAL_GPIO_WritePin(BUZZER_CTRL_GPIO_Port, BUZZER_CTRL_Pin,
                      sound_on ? GPIO_PIN_SET : GPIO_PIN_RESET);
    is_sounding = sound_on;
}

HAL_StatusTypeDef BSP_Buzzer_Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOD_CLK_ENABLE();
    ready = true;
    BSP_Buzzer_Stop();
    gpio.Pin = BUZZER_CTRL_Pin;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(BUZZER_CTRL_GPIO_Port, &gpio);
    return HAL_OK;
}

void BSP_Buzzer_SetMode(BSP_BuzzerMode new_mode)
{
    if (new_mode == BSP_BUZZER_OFF)
    {
        BSP_Buzzer_Stop();
        return;
    }
    if (!ready || is_muted || (new_mode != BSP_BUZZER_ON && new_mode != BSP_BUZZER_ALARM))
    {
        return;
    }
    if (mode == new_mode && tone_duration == 0U)
    {
        return;
    }

    mode = new_mode;
    tone_duration = 0U;
    phase_started_at = HAL_GetTick();
    Buzzer_WriteOutput(true);
}

BSP_BuzzerMode BSP_Buzzer_GetMode(void)
{
    return mode;
}
void BSP_Buzzer_On(void)
{
    BSP_Buzzer_SetMode(BSP_BUZZER_ON);
}
void BSP_Buzzer_Toggle(void)
{
    BSP_Buzzer_SetMode(is_sounding ? BSP_BUZZER_OFF : BSP_BUZZER_ON);
}
void BSP_Buzzer_Beep(uint32_t duration_ms)
{
    if (!ready || is_muted || duration_ms == 0U)
    {
        return;
    }
    mode = BSP_BUZZER_ON;
    phase_started_at = HAL_GetTick();
    tone_duration = duration_ms;
    Buzzer_WriteOutput(true);
}
void BSP_Buzzer_Stop(void)
{
    mode = BSP_BUZZER_OFF;
    tone_duration = 0U;
    if (ready)
    {
        Buzzer_WriteOutput(false);
    }
}
void BSP_Buzzer_SetMuted(bool muted)
{
    is_muted = muted;
    if (muted)
    {
        BSP_Buzzer_Stop();
    }
}
bool BSP_Buzzer_IsMuted(void)
{
    return is_muted;
}
bool BSP_Buzzer_IsActive(void)
{
    return is_sounding;
}
void BSP_Buzzer_Poll(void)
{
    const uint32_t now = HAL_GetTick();
    const uint32_t elapsed = now - phase_started_at;

    if (mode == BSP_BUZZER_ALARM)
    {
        const uint32_t phase_ms = is_sounding ? BUZZER_ALARM_ON_MS : BUZZER_ALARM_OFF_MS;
        if (elapsed >= phase_ms)
        {
            phase_started_at = now;
            Buzzer_WriteOutput(!is_sounding);
        }
    }
    else if (tone_duration != 0U && elapsed >= tone_duration)
    {
        BSP_Buzzer_Stop();
    }
}
