#include "bsp_delay.h"
#include <stdbool.h>

#define DELAY_COUNTER_HZ 1000000U

static TIM_HandleTypeDef delay_timer;
static bool delay_ready;

HAL_StatusTypeDef BSP_Delay_Init(void)
{
    RCC_ClkInitTypeDef clocks;
    uint32_t flash_latency;
    uint32_t timer_clock_hz;
    HAL_StatusTypeDef status;

    if (delay_ready)
    {
        return HAL_OK;
    }

    HAL_RCC_GetClockConfig(&clocks, &flash_latency);
    timer_clock_hz = HAL_RCC_GetPCLK1Freq();
    if (clocks.APB1CLKDivider != RCC_HCLK_DIV1)
    {
        timer_clock_hz *= 2U;
    }
    if (timer_clock_hz < DELAY_COUNTER_HZ || timer_clock_hz % DELAY_COUNTER_HZ != 0U)
    {
        return HAL_ERROR;
    }

    __HAL_RCC_TIM7_CLK_ENABLE();
    delay_timer.Instance = TIM7;
    delay_timer.Init.Prescaler = timer_clock_hz / DELAY_COUNTER_HZ - 1U;
    delay_timer.Init.CounterMode = TIM_COUNTERMODE_UP;
    delay_timer.Init.Period = UINT16_MAX;
    delay_timer.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    delay_timer.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

    status = HAL_TIM_Base_Init(&delay_timer);
    if (status == HAL_OK)
    {
        status = HAL_TIM_Base_Start(&delay_timer);
    }
    delay_ready = (status == HAL_OK);
    return status;
}

HAL_StatusTypeDef BSP_DelayUs(uint32_t microseconds)
{
    HAL_StatusTypeDef status;
    uint16_t previous;
    uint16_t current;

    if (microseconds == 0U)
    {
        return HAL_OK;
    }
    if (!delay_ready)
    {
        status = BSP_Delay_Init();
        if (status != HAL_OK)
        {
            return status;
        }
    }

    /* Start on a tick boundary so the first counted tick is a full microsecond. */
    previous = (uint16_t)__HAL_TIM_GET_COUNTER(&delay_timer);
    do
    {
        current = (uint16_t)__HAL_TIM_GET_COUNTER(&delay_timer);
    } while (current == previous);
    previous = current;

    while (microseconds != 0U)
    {
        uint16_t elapsed;

        current = (uint16_t)__HAL_TIM_GET_COUNTER(&delay_timer);
        /* Unsigned 16-bit subtraction follows the timer across wraparound. */
        elapsed = (uint16_t)(current - previous);
        if (elapsed >= microseconds)
        {
            break;
        }
        microseconds -= elapsed;
        previous = current;
    }
    return HAL_OK;
}
