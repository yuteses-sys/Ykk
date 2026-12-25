#include "bsp_rs485.h"
#include "usart.h"

void BSP_RS485_Init(void)
{
    HAL_GPIO_WritePin(RS485_DIR_GPIO_Port, RS485_DIR_Pin, GPIO_PIN_RESET);
}

HAL_StatusTypeDef BSP_RS485_Send(const uint8_t *data, uint16_t size, uint32_t timeout_ms)
{
    if (data == NULL || size == 0U)
    {
        return HAL_ERROR;
    }

    HAL_GPIO_WritePin(RS485_DIR_GPIO_Port, RS485_DIR_Pin, GPIO_PIN_SET);

    HAL_StatusTypeDef Status = HAL_UART_Transmit(&huart3, data, size, timeout_ms);
    HAL_GPIO_WritePin(RS485_DIR_GPIO_Port, RS485_DIR_Pin, GPIO_PIN_RESET);
    return Status;
}

HAL_StatusTypeDef BSP_RS485_Receive(uint8_t *data, uint16_t size, uint32_t timeout_ms)
{
    if (data == NULL || size == 0U)
    {
        return HAL_ERROR;
    }

    return HAL_UART_Receive(&huart3, data, size, timeout_ms);
}
