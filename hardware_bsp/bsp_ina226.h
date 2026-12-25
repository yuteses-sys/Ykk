#ifndef BSP_INA226_H
#define BSP_INA226_H

#include "stm32f4xx_hal.h"

/* Call after MX_I2C1_Init(). Write to value only on success. */
HAL_StatusTypeDef INA226_ReadReg16(uint8_t reg, uint16_t *value);

/* Return the voltage in volts. Update the output only on success. */
HAL_StatusTypeDef INA226_ReadBusVoltage(float *voltage_v);
HAL_StatusTypeDef INA226_ReadShuntVoltage(float *voltage_v);

/* Return the current in amperes. Update the output only on success. */
HAL_StatusTypeDef INA226_ReadCurrent(float *Current);

#endif
