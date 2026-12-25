#ifndef BSP_UART1_H
#define BSP_UART1_H

#include "stm32f4xx_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Call only after MX_USART1_UART_Init(). Polling mode, main loop only. */
HAL_StatusTypeDef BSP_UART1_Send(const uint8_t *data, uint16_t size);
/* HAL_TIMEOUT means no byte arrived; it is normal when the line is idle. */
HAL_StatusTypeDef BSP_UART1_ReadByte(uint8_t *data);

#ifdef __cplusplus
}
#endif

#endif
