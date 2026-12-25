#ifndef BSP_RS485_H
#define BSP_RS485_H

#include "stm32f4xx_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 在 MX_GPIO_Init() 和 MX_USART3_UART_Init() 之后调用，默认进入接收状态。
 * 收发接口由同一调用方在主循环或任务中顺序调用。 */
void BSP_RS485_Init(void);

/* 阻塞发送 data 中的 size 个字节，timeout_ms 为本次发送的超时时间。
 * HAL 返回后恢复接收状态，并返回原始 HAL 状态。 */
HAL_StatusTypeDef BSP_RS485_Send(const uint8_t *data, uint16_t size, uint32_t timeout_ms);

/* 阻塞接收 size 个字节到 data，timeout_ms 为整次接收的超时时间。
 * data 的可写容量至少为 size 字节。只有返回 HAL_OK 才表示收满。 */
HAL_StatusTypeDef BSP_RS485_Receive(uint8_t *data, uint16_t size, uint32_t timeout_ms);

#ifdef __cplusplus
}
#endif

#endif
