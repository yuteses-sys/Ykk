#ifndef BSP_MOTOR_H
#define BSP_MOTOR_H

#include "stm32f4xx_hal.h"

#define MOTOR_DUTY_MAX_PERMILLE 1000

/* Start the TIM2 encoder interface and read its 32-bit counter. */
HAL_StatusTypeDef Motor_EncoderStart(void);
uint32_t Motor_EncoderReadCount(void);

/* The actual change between samples must be less than half the counter range. */
int32_t Motor_EncoderCalcDelta(uint32_t previous_count, uint32_t current_count);

/* elapsed_ms and counts_per_rev must both be greater than zero. */
HAL_StatusTypeDef Motor_EncoderCalcRpm(int32_t delta_count, uint32_t elapsed_ms,
                                      uint32_t counts_per_rev, float *rpm);

/* Initialize both PWM outputs with the driver disabled. */
HAL_StatusTypeDef Motor_Init(void);
void Motor_Stop(void);

/* Call from the motor control context after Motor_Init succeeds.
 * Signed duty is clamped to +/-1000. Zero stops the motor. */
HAL_StatusTypeDef Motor_SetDuty(int16_t duty_permille);

#endif
