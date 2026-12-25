#include "bsp_ds18b20.h"
#include "bsp_delay.h"

#define DS18B20_RESET_LOW_US       500U
#define DS18B20_PRESENCE_SAMPLE_US  70U
#define DS18B20_RESET_RECOVERY_US  480U
#define DS18B20_SKIP_ROM            0xCCU
#define DS18B20_CONVERT_T           0x44U
#define DS18B20_READ_SCRATCHPAD     0xBEU
#define DS18B20_SCRATCHPAD_SIZE     9U
#define DS18B20_CRC_POLYNOMIAL      0x8CU

HAL_StatusTypeDef DS18B20_Reset(GPIO_TypeDef *port, uint16_t pin)
{
    HAL_StatusTypeDef status;
    GPIO_PinState presence;

    if (port == NULL || pin == 0U)
    {
        return HAL_ERROR;
    }
    status = BSP_Delay_Init();
    if (status != HAL_OK)
    {
        return status;
    }
    if (HAL_GPIO_ReadPin(port, pin) != GPIO_PIN_SET)
    {
        return HAL_ERROR;
    }
    HAL_GPIO_WritePin(port, pin, GPIO_PIN_RESET);
    status = BSP_DelayUs(DS18B20_RESET_LOW_US);
    /* With open-drain output, setting the pin releases DQ. */
    HAL_GPIO_WritePin(port, pin, GPIO_PIN_SET);
    if (status != HAL_OK)
    {
        return status;
    }
    status = BSP_DelayUs(DS18B20_PRESENCE_SAMPLE_US);
    if (status != HAL_OK)
    {
        return status;
    }
    presence = HAL_GPIO_ReadPin(port, pin);
    status = BSP_DelayUs(DS18B20_RESET_RECOVERY_US - DS18B20_PRESENCE_SAMPLE_US);
    if (status != HAL_OK)
    {
        return status;
    }
    if (presence != GPIO_PIN_RESET || HAL_GPIO_ReadPin(port, pin) != GPIO_PIN_SET)
    {
        return HAL_ERROR;
    }

    return HAL_OK;
}

static HAL_StatusTypeDef DS18B20_WriteBit(uint8_t Data, GPIO_TypeDef *port, uint16_t pin)
{
    const uint32_t low_us = Data != 0U ? 6U : 65U;
    const uint32_t recovery_us = Data != 0U ? 64U : 5U;
    const uint32_t interrupts = __get_PRIMASK();
    HAL_StatusTypeDef Status;

    __disable_irq();
    HAL_GPIO_WritePin(port, pin, GPIO_PIN_RESET);
    Status = BSP_DelayUs(low_us);
    HAL_GPIO_WritePin(port, pin, GPIO_PIN_SET);
    __set_PRIMASK(interrupts);

    if (Status != HAL_OK)return Status;
    return BSP_DelayUs(recovery_us);
}

static HAL_StatusTypeDef DS18B20_ReadBit(GPIO_TypeDef *port, uint16_t pin, uint8_t *Data)
{
    const uint32_t interrupts = __get_PRIMASK();
    HAL_StatusTypeDef Status;
    GPIO_PinState level;

    __disable_irq();
    HAL_GPIO_WritePin(port, pin, GPIO_PIN_RESET);
    Status = BSP_DelayUs(2U);
    HAL_GPIO_WritePin(port, pin, GPIO_PIN_SET);
    if (Status == HAL_OK)Status = BSP_DelayUs(8U);
    level = HAL_GPIO_ReadPin(port, pin);
    __set_PRIMASK(interrupts);

    if (Status != HAL_OK)return Status;
    Status = BSP_DelayUs(60U);
    if (Status != HAL_OK)return Status;

    *Data = level == GPIO_PIN_SET ? 1U : 0U;
    return HAL_OK;
}

static HAL_StatusTypeDef DS18B20_WriteByte(uint8_t Data, GPIO_TypeDef *port, uint16_t pin)
{
    uint8_t bit;

    for (bit = 0U; bit < 8U; bit++)
    {
        HAL_StatusTypeDef Status = DS18B20_WriteBit(Data & 1U, port, pin);
        if (Status != HAL_OK)return Status;
        Data >>= 1U;
    }

    return HAL_OK;
}

static HAL_StatusTypeDef DS18B20_ReadByte(GPIO_TypeDef *port, uint16_t pin, uint8_t *Data)
{
    uint8_t bit;
    uint8_t value = 0U;

    for (bit = 0U; bit < 8U; bit++)
    {
        uint8_t bit_value;
        HAL_StatusTypeDef Status = DS18B20_ReadBit(port, pin, &bit_value);
        if (Status != HAL_OK)return Status;
        value |= (uint8_t)(bit_value << bit);
    }

    *Data = value;
    return HAL_OK;
}

static HAL_StatusTypeDef DS18B20_SendCommand(GPIO_TypeDef *port, uint16_t pin, uint8_t command)
{
    HAL_StatusTypeDef Status = DS18B20_Reset(port, pin);
    if (Status != HAL_OK)return Status;

    Status = DS18B20_WriteByte(DS18B20_SKIP_ROM, port, pin);
    if (Status != HAL_OK)return Status;

    return DS18B20_WriteByte(command, port, pin);
}

static uint8_t DS18B20_CalculateCrc(const uint8_t *data, uint8_t size)
{
    uint8_t crc = 0U;
    uint8_t index;

    for (index = 0U; index < size; index++)
    {
        uint8_t bit;
        crc ^= data[index];
        for (bit = 0U; bit < 8U; bit++)
        {
            const uint8_t low_bit = crc & 1U;
            crc >>= 1U;
            if (low_bit != 0U)crc ^= DS18B20_CRC_POLYNOMIAL;
        }
    }
    return crc;
}

HAL_StatusTypeDef DS18B20_StartConversion(GPIO_TypeDef *port, uint16_t pin)
{
    return DS18B20_SendCommand(port, pin, DS18B20_CONVERT_T);
}

HAL_StatusTypeDef DS18B20_ReadTemperature(GPIO_TypeDef *port, uint16_t pin, float *temperature_c)
{
    uint8_t data[DS18B20_SCRATCHPAD_SIZE];
    uint8_t index;
    uint8_t unused_bits;
    uint16_t raw;
    HAL_StatusTypeDef Status;

    if (temperature_c == NULL)return HAL_ERROR;
    Status = DS18B20_SendCommand(port, pin, DS18B20_READ_SCRATCHPAD);
    if (Status != HAL_OK)return Status;

    for (index = 0U; index < DS18B20_SCRATCHPAD_SIZE; index++)
    {
        Status = DS18B20_ReadByte(port, pin, &data[index]);
        if (Status != HAL_OK)return Status;
    }

    /* Check the config's fixed bits as well, since an all-zero read has CRC 0. */
    if ((data[4] & 0x9FU) != 0x1FU ||
        DS18B20_CalculateCrc(data, DS18B20_SCRATCHPAD_SIZE - 1U) != data[8])
    {
        return HAL_ERROR;
    }

    raw = ((uint16_t)data[1] << 8) | data[0];
    unused_bits = 3U - ((data[4] >> 5U) & 3U);
    raw &= (uint16_t)(UINT16_MAX << unused_bits);
    *temperature_c = (int16_t)raw * 0.0625f;
    return HAL_OK;
}
