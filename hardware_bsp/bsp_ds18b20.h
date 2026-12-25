#ifndef BSP_DS18B20_H
#define BSP_DS18B20_H

#include "stm32f4xx_hal.h"

#define DS18B20_CONVERSION_TIME_MS 750U

/* Call after GPIO initialization. HAL_OK indicates a presence pulse. */
HAL_StatusTypeDef DS18B20_Reset(GPIO_TypeDef *port, uint16_t pin);

/* One externally powered sensor per open-drain bus. */
HAL_StatusTypeDef DS18B20_StartConversion(GPIO_TypeDef *port, uint16_t pin);
/* Call after conversion completes. Update temperature_c only on success. */
HAL_StatusTypeDef DS18B20_ReadTemperature(GPIO_TypeDef *port, uint16_t pin, float *temperature_c);

#endif
