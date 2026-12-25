#ifndef BSP_ICM20948_H
#define BSP_ICM20948_H

#include "stm32f4xx_hal.h"

typedef struct
{
    int16_t accel_x;
    int16_t accel_y;
    int16_t accel_z;
    int16_t gyro_x;
    int16_t gyro_y;
    int16_t gyro_z;
} ICM20948_RawData;

HAL_StatusTypeDef ICM20948_ReadRegisters(uint8_t address_7bit, uint8_t start_reg,
                                        uint8_t *data, uint16_t size);
HAL_StatusTypeDef ICM20948_WriteRegister(uint8_t address_7bit, uint8_t reg, uint8_t value);
HAL_StatusTypeDef ICM20948_SelectBank(uint8_t address_7bit, uint8_t bank);
HAL_StatusTypeDef ICM20948_ReadWhoAmI(uint8_t address_7bit, uint8_t *id);
HAL_StatusTypeDef ICM20948_Init(uint8_t address_7bit);
HAL_StatusTypeDef ICM20948_SetAccelRange(uint8_t address_7bit, uint8_t range_code);
HAL_StatusTypeDef ICM20948_SetGyroRange(uint8_t address_7bit, uint8_t range_code);
HAL_StatusTypeDef ICM20948_ReadRaw(uint8_t address_7bit, ICM20948_RawData *data);

#endif
