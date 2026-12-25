#include "bsp_icm20948.h"
#include "i2c.h"

#define ICM20948_ADDRESS_LOW         0x68U
#define ICM20948_ADDRESS_HIGH        0x69U
#define ICM20948_I2C_TIMEOUT_MS       20U
#define ICM20948_STARTUP_DELAY_MS     50U

#define ICM20948_REG_BANK_SEL         0x7FU
#define ICM20948_BANK_SHIFT           4U
#define ICM20948_BANK_COUNT           4U

/* User Bank 0 */
#define ICM20948_REG_WHO_AM_I         0x00U
#define ICM20948_DEVICE_ID            0xEAU
#define ICM20948_REG_PWR_MGMT_1       0x06U
#define ICM20948_REG_PWR_MGMT_2       0x07U
#define ICM20948_REG_ACCEL_XOUT_H     0x2DU
#define ICM20948_CLOCK_AUTO           0x01U
#define ICM20948_ENABLE_ALL_AXES      0x00U

/* User Bank 2 */
#define ICM20948_REG_GYRO_CONFIG_1    0x01U
#define ICM20948_REG_ACCEL_CONFIG     0x14U
#define ICM20948_GYRO_RANGE_MASK      0x06U
#define ICM20948_GYRO_RANGE_SHIFT     1U
#define ICM20948_RANGE_MAX_CODE       3U

HAL_StatusTypeDef ICM20948_ReadRegisters(uint8_t address_7bit, uint8_t start_reg,
                                        uint8_t *data, uint16_t size)
{
    if((address_7bit != ICM20948_ADDRESS_LOW && address_7bit != ICM20948_ADDRESS_HIGH) ||
       data == NULL || size == 0U)return HAL_ERROR;

    return HAL_I2C_Mem_Read(&hi2c1, (uint16_t)(address_7bit << 1U), start_reg,
                            I2C_MEMADD_SIZE_8BIT, data, size, ICM20948_I2C_TIMEOUT_MS);
}

HAL_StatusTypeDef ICM20948_WriteRegister(uint8_t address_7bit, uint8_t reg, uint8_t value)
{
    if(address_7bit != ICM20948_ADDRESS_LOW && address_7bit != ICM20948_ADDRESS_HIGH)return HAL_ERROR;

    return HAL_I2C_Mem_Write(&hi2c1, (uint16_t)(address_7bit << 1U), reg,
                             I2C_MEMADD_SIZE_8BIT, &value, 1U, ICM20948_I2C_TIMEOUT_MS);
}

HAL_StatusTypeDef ICM20948_SelectBank(uint8_t address_7bit, uint8_t bank)
{
    if(bank >= ICM20948_BANK_COUNT)return HAL_ERROR;

    return ICM20948_WriteRegister(address_7bit, ICM20948_REG_BANK_SEL,
                                  (uint8_t)(bank << ICM20948_BANK_SHIFT));
}

HAL_StatusTypeDef ICM20948_ReadWhoAmI(uint8_t address_7bit, uint8_t *id)
{
    uint8_t value;

    if(id == NULL)return HAL_ERROR;

    HAL_StatusTypeDef Status = ICM20948_SelectBank(address_7bit, 0U);
    if(Status != HAL_OK)return Status;

    Status = ICM20948_ReadRegisters(address_7bit, ICM20948_REG_WHO_AM_I, &value, 1U);
    if(Status != HAL_OK)return Status;

    *id = value;
    return HAL_OK;
}

HAL_StatusTypeDef ICM20948_Init(uint8_t address_7bit)
{
    uint8_t id;

    HAL_StatusTypeDef Status = ICM20948_ReadWhoAmI(address_7bit, &id);
    if(Status != HAL_OK)return Status;
    if(id != ICM20948_DEVICE_ID)return HAL_ERROR;

    Status = ICM20948_WriteRegister(address_7bit, ICM20948_REG_PWR_MGMT_1,
                                  ICM20948_CLOCK_AUTO);
    if(Status != HAL_OK)return Status;

    Status = ICM20948_WriteRegister(address_7bit, ICM20948_REG_PWR_MGMT_2,
                                  ICM20948_ENABLE_ALL_AXES);
    if(Status != HAL_OK)return Status;

    HAL_Delay(ICM20948_STARTUP_DELAY_MS);

    return HAL_OK;
}

HAL_StatusTypeDef ICM20948_SetAccelRange(uint8_t address_7bit, uint8_t range_code)
{
    uint8_t raw[1];

    HAL_StatusTypeDef Status = ICM20948_SelectBank(address_7bit, 2U);
    if(Status != HAL_OK)return Status;

    Status = ICM20948_ReadRegisters(address_7bit, ICM20948_REG_ACCEL_CONFIG, raw, sizeof(raw));
    if(Status != HAL_OK)return Status;
    
    if(range_code > 3U)return HAL_ERROR;
    range_code =(raw[0] & 0xF9) | (range_code << 1);

    Status = ICM20948_WriteRegister(address_7bit, ICM20948_REG_ACCEL_CONFIG, range_code);
    if(Status != HAL_OK)return Status;

    return HAL_OK;
}

HAL_StatusTypeDef ICM20948_SetGyroRange(uint8_t address_7bit, uint8_t range_code)
{
    uint8_t config;

    if(range_code > ICM20948_RANGE_MAX_CODE)return HAL_ERROR;

    HAL_StatusTypeDef Status = ICM20948_SelectBank(address_7bit, 2U);
    if(Status != HAL_OK)return Status;

    Status = ICM20948_ReadRegisters(address_7bit, ICM20948_REG_GYRO_CONFIG_1, &config, 1U);
    if(Status != HAL_OK)return Status;

    config = (uint8_t)((config & ~ICM20948_GYRO_RANGE_MASK) |
                      ((uint32_t)range_code << ICM20948_GYRO_RANGE_SHIFT));

    return ICM20948_WriteRegister(address_7bit, ICM20948_REG_GYRO_CONFIG_1, config);
}

HAL_StatusTypeDef ICM20948_ReadRaw(uint8_t address_7bit, ICM20948_RawData *data)
{
    uint8_t raw[12];
    if(data == NULL)return HAL_ERROR;

    HAL_StatusTypeDef Status = ICM20948_SelectBank(address_7bit, 0U);
    if(Status != HAL_OK)return Status;

    Status = ICM20948_ReadRegisters(address_7bit, ICM20948_REG_ACCEL_XOUT_H, raw, sizeof(raw));
    if(Status != HAL_OK)return Status;

    data->accel_x = (int16_t)((raw[0] << 8) | raw[1]);
    data->accel_y = (int16_t)((raw[2] << 8) | raw[3]);
    data->accel_z = (int16_t)((raw[4] << 8) | raw[5]);
    data->gyro_x = (int16_t)((raw[6] << 8) | raw[7]);
    data->gyro_y = (int16_t)((raw[8] << 8) | raw[9]);
    data->gyro_z = (int16_t)((raw[10] << 8) | raw[11]);

    return HAL_OK;
}
