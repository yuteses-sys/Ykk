#include "bsp_uart1.h"
#include "usart.h"

#define UART1_TX_TIMEOUT_MS 100U
#define UART1_RX_TIMEOUT_MS 1U

HAL_StatusTypeDef BSP_UART1_Send(const uint8_t *data, uint16_t size)
{
    if ((data == NULL) || (size == 0U))
    {
        return HAL_ERROR;
    }

    return HAL_UART_Transmit(&huart1, data, size, UART1_TX_TIMEOUT_MS);
}

HAL_StatusTypeDef BSP_UART1_ReadByte(uint8_t *data)
{
    if (data == NULL)
    {
        return HAL_ERROR;
    }

    return HAL_UART_Receive(&huart1, data, 1U, UART1_RX_TIMEOUT_MS);
}
