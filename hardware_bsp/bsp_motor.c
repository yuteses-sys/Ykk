#include "bsp_motor.h"
#include "main.h"
#include "tim.h"

#define MOTOR_ENCODER_CHANNELS   TIM_CHANNEL_ALL
#define MOTOR_RIGHT_PWM_CHANNEL  TIM_CHANNEL_1
#define MOTOR_LEFT_PWM_CHANNEL   TIM_CHANNEL_2
#define MOTOR_PWM_UPDATE_TIMEOUT_MS 2U

/* TIM_CHANNEL_ALL indicates that the driver is disabled. */
static uint32_t motor_active_channel = TIM_CHANNEL_ALL;

HAL_StatusTypeDef Motor_EncoderStart(void)
{
   return HAL_TIM_Encoder_Start(&htim2, MOTOR_ENCODER_CHANNELS); 
}

uint32_t Motor_EncoderReadCount(void)
{
    uint32_t count = __HAL_TIM_GET_COUNTER(&htim2);
    return count; 
}

int32_t Motor_EncoderCalcDelta(uint32_t previous_count, uint32_t current_count)
{
    uint32_t count = current_count - previous_count;

    if(count <= INT32_MAX)return (int32_t)count;

    return (int32_t)((int64_t)count - 0x100000000LL);
}

HAL_StatusTypeDef Motor_EncoderCalcRpm(int32_t delta_count, uint32_t elapsed_ms,
                                      uint32_t counts_per_rev, float *rpm)
{
    if (elapsed_ms == 0U || counts_per_rev == 0U || rpm == NULL)
    {
        return HAL_ERROR;
    }

    float revolutions = (float)delta_count / counts_per_rev;
    float intervals_per_minute = 60000.0f / elapsed_ms;

    *rpm = revolutions * intervals_per_minute;

    return HAL_OK;
}

HAL_StatusTypeDef Motor_Init(void)
{
    Motor_Stop();

    HAL_StatusTypeDef Status = HAL_TIM_PWM_Start(&htim1, MOTOR_RIGHT_PWM_CHANNEL);
    if(Status != HAL_OK)return Status;

    Status = HAL_TIM_PWM_Start(&htim1, MOTOR_LEFT_PWM_CHANNEL);
    if(Status != HAL_OK)
    {
        (void)HAL_TIM_PWM_Stop(&htim1, MOTOR_RIGHT_PWM_CHANNEL);
        return Status;
    }

    return HAL_OK;
}

void Motor_Stop(void)
{
    HAL_GPIO_WritePin(MOTOR_R_EN_GPIO_Port, MOTOR_R_EN_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(MOTOR_L_EN_GPIO_Port, MOTOR_L_EN_Pin, GPIO_PIN_RESET);

    __HAL_TIM_SET_COMPARE(&htim1, MOTOR_RIGHT_PWM_CHANNEL, 0U);
    __HAL_TIM_SET_COMPARE(&htim1, MOTOR_LEFT_PWM_CHANNEL, 0U);
    motor_active_channel = TIM_CHANNEL_ALL;
}

HAL_StatusTypeDef Motor_SetDuty(int16_t duty_permille)
{
    if(htim1.Instance == NULL)return HAL_ERROR;

    if(duty_permille == 0)
    {
        Motor_Stop();
        return HAL_OK;
    }

    if(HAL_TIM_GetChannelState(&htim1, MOTOR_RIGHT_PWM_CHANNEL) != HAL_TIM_CHANNEL_STATE_BUSY ||
       HAL_TIM_GetChannelState(&htim1, MOTOR_LEFT_PWM_CHANNEL) != HAL_TIM_CHANNEL_STATE_BUSY)
    {
        Motor_Stop();
        return HAL_ERROR;
    }

    if(duty_permille > MOTOR_DUTY_MAX_PERMILLE)duty_permille = MOTOR_DUTY_MAX_PERMILLE;
    else if(duty_permille < -MOTOR_DUTY_MAX_PERMILLE)duty_permille = -MOTOR_DUTY_MAX_PERMILLE;

    uint32_t channel = duty_permille > 0 ? MOTOR_RIGHT_PWM_CHANNEL : MOTOR_LEFT_PWM_CHANNEL;
    uint32_t duty_magnitude = (uint32_t)(duty_permille > 0 ? duty_permille : -duty_permille);
    uint32_t period_counts = __HAL_TIM_GET_AUTORELOAD(&htim1) + 1U;
    uint32_t compare = period_counts * duty_magnitude / MOTOR_DUTY_MAX_PERMILLE;

    if(channel == motor_active_channel)
    {
        __HAL_TIM_SET_COMPARE(&htim1, channel, compare);
        return HAL_OK;
    }

    Motor_Stop();
    __HAL_TIM_SET_COMPARE(&htim1, channel, compare);

    /* Wait for a new update to latch both compare values before enabling the driver. */
    __HAL_TIM_CLEAR_FLAG(&htim1, TIM_FLAG_UPDATE);
    uint32_t start_ms = HAL_GetTick();
    while(!__HAL_TIM_GET_FLAG(&htim1, TIM_FLAG_UPDATE))
    {
        if(HAL_GetTick() - start_ms >= MOTOR_PWM_UPDATE_TIMEOUT_MS)
        {
            Motor_Stop();
            return HAL_TIMEOUT;
        }
    }

    HAL_GPIO_WritePin(MOTOR_R_EN_GPIO_Port, MOTOR_R_EN_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(MOTOR_L_EN_GPIO_Port, MOTOR_L_EN_Pin, GPIO_PIN_SET);
    motor_active_channel = channel;
    return HAL_OK;
}
