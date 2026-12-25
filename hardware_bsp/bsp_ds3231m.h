#ifndef BSP_DS3231M_H
#define BSP_DS3231M_H

#include <stdbool.h>
#include "stm32f4xx_hal.h"

typedef struct
{
    uint16_t year;
    uint8_t month;
    uint8_t day;
    uint8_t weekday;
    uint8_t hours;
    uint8_t minutes;
    uint8_t seconds;
    bool oscillator_stopped;
} DS3231M_DateTime;

uint8_t DS3231M_BcdToDec(uint8_t bcd);
HAL_StatusTypeDef DS3231M_ReadRegisters(uint8_t start_reg, uint8_t *data, uint16_t size);
HAL_StatusTypeDef DS3231M_ReadSeconds(uint8_t *seconds);
HAL_StatusTypeDef DS3231M_ReadDateTime(DS3231M_DateTime *date_time);
uint8_t DS3231M_DaysInMonth(uint16_t year, uint8_t month);
HAL_StatusTypeDef DS3231M_SetDateTime(const DS3231M_DateTime *date_time);

#endif
