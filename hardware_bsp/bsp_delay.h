#ifndef BSP_DELAY_H
#define BSP_DELAY_H

#include "stm32f4xx_hal.h"

/* Call after system clock setup, before starting a timing-sensitive transaction. */
HAL_StatusTypeDef BSP_Delay_Init(void);

/* Blocking microsecond delay. Initializes TIM7 on first use if needed. */
HAL_StatusTypeDef BSP_DelayUs(uint32_t microseconds);

#endif
