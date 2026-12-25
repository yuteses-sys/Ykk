#include "bsp_ina226.h"
#include "i2c.h"

#define INA226_Reg                  0x02U
#define INA226_SHUNT_VOLTAGE_REG    0x01U
#define INA226_RES                  0.01f


HAL_StatusTypeDef INA226_ReadReg16(uint8_t reg, uint16_t *value)
{

    uint8_t rx[2];

    HAL_StatusTypeDef status = HAL_I2C_Mem_Read(
        &hi2c1, 0x40U << 1, reg, I2C_MEMADD_SIZE_8BIT, rx, sizeof(rx), 20U);

    if (status != HAL_OK)return status;

    *value = ((uint16_t)rx[0] << 8) | rx[1];

    return HAL_OK;
}

HAL_StatusTypeDef INA226_ReadBusVoltage(float *voltage_v)
{
    uint16_t date;
    if(voltage_v == NULL)return HAL_ERROR;

    HAL_StatusTypeDef Status = INA226_ReadReg16(INA226_Reg, &date);

    if (Status != HAL_OK)return Status;

    *voltage_v = date * 0.00125f;

    return HAL_OK;
}

HAL_StatusTypeDef INA226_ReadShuntVoltage(float *voltage_v)
{
    uint16_t raw;
    HAL_StatusTypeDef status;

    if (voltage_v == NULL)
    {
        return HAL_ERROR;
    }

    status = INA226_ReadReg16(INA226_SHUNT_VOLTAGE_REG, &raw);
    if (status != HAL_OK)
    {
        return status;
    }

    /* The shunt register holds a signed count with 2.5 uV per count. */
    *voltage_v = (int16_t)raw * 0.0000025f;
    return HAL_OK;
}

HAL_StatusTypeDef INA226_ReadCurrent(float *Current)
{
    float shunt_voltage_v;
    if (Current == NULL)return HAL_ERROR;

    HAL_StatusTypeDef Status = INA226_ReadShuntVoltage(&shunt_voltage_v);

    if (Status != HAL_OK)return Status;

    *Current = shunt_voltage_v / INA226_RES;

    return HAL_OK;
}
