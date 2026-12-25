#ifndef BSP_BUZZER_H
#define BSP_BUZZER_H

#include <stdbool.h>
#include "stm32f4xx_hal.h"

typedef enum
{
    BSP_BUZZER_OFF,
    BSP_BUZZER_ON,
    BSP_BUZZER_ALARM
} BSP_BuzzerMode;

/* Initialize PD15 as an active-high output and start silent. */
HAL_StatusTypeDef BSP_Buzzer_Init(void);
void BSP_Buzzer_SetMode(BSP_BuzzerMode mode);
BSP_BuzzerMode BSP_Buzzer_GetMode(void);
void BSP_Buzzer_On(void);
void BSP_Buzzer_Toggle(void);
void BSP_Buzzer_Beep(uint32_t duration_ms);
void BSP_Buzzer_Stop(void);
void BSP_Buzzer_SetMuted(bool muted);
bool BSP_Buzzer_IsMuted(void);
bool BSP_Buzzer_IsActive(void);
/* Call from the main loop to update timed tones and the alarm pattern. */
void BSP_Buzzer_Poll(void);

#endif
