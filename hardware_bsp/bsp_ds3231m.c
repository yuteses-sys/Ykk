#include "bsp_ds3231m.h"
#include "i2c.h"
#include <stdbool.h>

#define DS3231M_ADDRESS_7BIT  0x68U
#define DS3231M_TIMEOUT_MS    20U
#define DS3231M_REG_SECONDS   0x00U
#define DS3231M_REG_CONTROL   0x0EU
#define DS3231M_REG_STATUS    0x0FU
#define DS3231M_OSF           0x80U
#define DS3231M_EOSC          0x80U
#define DS3231M_CONV          0x20U
#define DS3231M_EN32KHZ       0x08U
#define DS3231M_ALARM_FLAGS   0x03U
#define DS3231M_SECONDS_MASK  0x7FU
#define DS3231M_HOUR_MODE_12  0x40U
#define DS3231M_HOUR_PM       0x20U
#define DS3231M_MONTH_CENTURY 0x80U

static bool DS3231M_IsValidBcd(uint8_t bcd)
{
    return (bcd >> 4U) <= 9U && (bcd & 0x0FU) <= 9U;
}

uint8_t DS3231M_BcdToDec(uint8_t bcd)
{
    const uint8_t tens = bcd >> 4U;
    const uint8_t ones = bcd & 0x0FU;

    return (uint8_t)(tens * 10U + ones);
}

HAL_StatusTypeDef DS3231M_ReadRegisters(uint8_t start_reg, uint8_t *data, uint16_t size)
{
    if (data == NULL || size == 0U)return HAL_ERROR;

    return HAL_I2C_Mem_Read(&hi2c1, DS3231M_ADDRESS_7BIT << 1U, start_reg,
                            I2C_MEMADD_SIZE_8BIT, data, size, DS3231M_TIMEOUT_MS);
}

HAL_StatusTypeDef DS3231M_ReadSeconds(uint8_t *seconds)
{
    uint8_t raw;
    uint8_t value;
    HAL_StatusTypeDef Status;

    if (seconds == NULL)return HAL_ERROR;

    Status = DS3231M_ReadRegisters(DS3231M_REG_SECONDS, &raw, 1U);
    if (Status != HAL_OK)return Status;

    raw &= DS3231M_SECONDS_MASK;
    if (!DS3231M_IsValidBcd(raw))return HAL_ERROR;

    value = DS3231M_BcdToDec(raw);
    if (value > 59U)return HAL_ERROR;

    *seconds = value;
    return HAL_OK;
}

HAL_StatusTypeDef DS3231M_ReadDateTime(DS3231M_DateTime *date_time)
{
    uint8_t raw[7];
    uint8_t seconds_bcd;
    uint8_t minutes_bcd;
    uint8_t hours_bcd;
    uint8_t day_bcd;
    uint8_t month_bcd;
    bool mode_12h;
    DS3231M_DateTime value;
    HAL_StatusTypeDef Status;

    if (date_time == NULL)return HAL_ERROR;

    Status = DS3231M_ReadRegisters(DS3231M_REG_SECONDS, raw, sizeof(raw));
    if (Status != HAL_OK)return Status;

    seconds_bcd = raw[0] & DS3231M_SECONDS_MASK;
    minutes_bcd = raw[1] & 0x7FU;
    mode_12h = (raw[2] & DS3231M_HOUR_MODE_12) != 0U;
    hours_bcd = raw[2] & (mode_12h ? 0x1FU : 0x3FU);
    day_bcd = raw[4] & 0x3FU;
    month_bcd = raw[5] & 0x1FU;

    if (!DS3231M_IsValidBcd(seconds_bcd) || !DS3231M_IsValidBcd(minutes_bcd) ||
        !DS3231M_IsValidBcd(hours_bcd) || !DS3231M_IsValidBcd(day_bcd) ||
        !DS3231M_IsValidBcd(month_bcd) || !DS3231M_IsValidBcd(raw[6]))
    {
        return HAL_ERROR;
    }

    value.seconds = DS3231M_BcdToDec(seconds_bcd);
    value.minutes = DS3231M_BcdToDec(minutes_bcd);
    value.hours = DS3231M_BcdToDec(hours_bcd);
    value.weekday = raw[3] & 0x07U;
    value.day = DS3231M_BcdToDec(day_bcd);
    value.month = DS3231M_BcdToDec(month_bcd);
    value.year = 2000U + DS3231M_BcdToDec(raw[6]);
    if ((raw[5] & DS3231M_MONTH_CENTURY) != 0U)value.year += 100U;

    if (mode_12h)
    {
        if (value.hours == 0U || value.hours > 12U)return HAL_ERROR;
        /* 12 AM maps to 0; 12 PM maps to 12. */
        value.hours %= 12U;
        if ((raw[2] & DS3231M_HOUR_PM) != 0U)value.hours += 12U;
    }

    if (value.seconds > 59U || value.minutes > 59U || value.hours > 23U ||
        value.weekday == 0U || value.day == 0U ||
        value.day > DS3231M_DaysInMonth(value.year, value.month))
    {
        return HAL_ERROR;
    }

    uint8_t rtc_status;
    Status = DS3231M_ReadRegisters(DS3231M_REG_STATUS, &rtc_status, 1U);
    if (Status != HAL_OK)return Status;
    value.oscillator_stopped = (rtc_status & DS3231M_OSF) != 0U;
    *date_time = value;
    return HAL_OK;
}

uint8_t DS3231M_DaysInMonth(uint16_t year, uint8_t month)
{
    static const uint8_t days[] = {31U, 28U, 31U, 30U, 31U, 30U,
                                   31U, 31U, 30U, 31U, 30U, 31U};
    if (month == 0U || month > sizeof(days)) return 0U;
    const bool leap = year % 4U == 0U && (year % 100U != 0U || year % 400U == 0U);
    return (uint8_t)(days[month - 1U] + (month == 2U && leap ? 1U : 0U));
}

static uint8_t DS3231M_DecToBcd(uint8_t value)
{
    return (uint8_t)(((value / 10U) << 4U) | (value % 10U));
}

HAL_StatusTypeDef DS3231M_SetDateTime(const DS3231M_DateTime *date_time)
{
    if (date_time == NULL || date_time->year < 2000U || date_time->year > 2099U ||
        date_time->day == 0U || date_time->day > DS3231M_DaysInMonth(date_time->year, date_time->month) ||
        date_time->hours > 23U || date_time->minutes > 59U || date_time->seconds > 59U) return HAL_ERROR;

    uint32_t days = date_time->day - 1U;
    for (uint16_t year = 2000U; year < date_time->year; ++year)
    {
        days += 365U + (year % 4U == 0U ? 1U : 0U);
    }
    for (uint8_t month = 1U; month < date_time->month; ++month)
    {
        days += DS3231M_DaysInMonth(date_time->year, month);
    }

    uint8_t control;
    HAL_StatusTypeDef status = DS3231M_ReadRegisters(DS3231M_REG_CONTROL, &control, 1U);
    if (status != HAL_OK) return status;
    if ((control & DS3231M_EOSC) != 0U)
    {
        control &= (uint8_t)~(DS3231M_EOSC | DS3231M_CONV);
        status = HAL_I2C_Mem_Write(&hi2c1, DS3231M_ADDRESS_7BIT << 1U, DS3231M_REG_CONTROL,
                                   I2C_MEMADD_SIZE_8BIT, &control, 1U, DS3231M_TIMEOUT_MS);
        if (status != HAL_OK) return status;
    }

    uint8_t registers[] = {DS3231M_DecToBcd(date_time->seconds), DS3231M_DecToBcd(date_time->minutes),
                           DS3231M_DecToBcd(date_time->hours), (uint8_t)((days + 6U) % 7U + 1U),
                           DS3231M_DecToBcd(date_time->day), DS3231M_DecToBcd(date_time->month),
                           DS3231M_DecToBcd((uint8_t)(date_time->year - 2000U))};
    status = HAL_I2C_Mem_Write(&hi2c1, DS3231M_ADDRESS_7BIT << 1U, DS3231M_REG_SECONDS,
                               I2C_MEMADD_SIZE_8BIT, registers, sizeof(registers), DS3231M_TIMEOUT_MS);
    if (status != HAL_OK) return status;

    uint8_t rtc_status;
    status = DS3231M_ReadRegisters(DS3231M_REG_STATUS, &rtc_status, 1U);
    if (status != HAL_OK) return status;
    /* Clear the stop flag only after setting the clock. Preserve the alarm flags. */
    rtc_status = (uint8_t)((rtc_status & DS3231M_EN32KHZ) | DS3231M_ALARM_FLAGS);
    return HAL_I2C_Mem_Write(&hi2c1, DS3231M_ADDRESS_7BIT << 1U, DS3231M_REG_STATUS,
                             I2C_MEMADD_SIZE_8BIT, &rtc_status, 1U, DS3231M_TIMEOUT_MS);
}
