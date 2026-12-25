#ifndef SENSOR_TASK_H
#define SENSOR_TASK_H

#include <stdbool.h>

#include "bsp_ds3231m.h"
#include "bsp_icm20948.h"

typedef struct
{
    HAL_StatusTypeDef status;
    bool valid;
    uint32_t sampled_ms; /* HAL tick of the last successful read. */
} SensorReadingStatus;

typedef struct
{
    float bus_voltage_v;
    float voltage_average_v;
    float voltage_peak_v;
    float current_a;
    float current_average_a; /* Sliding mean of absolute current. */
    float current_peak_a;    /* Highest absolute current in the same window. */
    float power_w;
    float power_average_w;   /* Signed sliding mean. */
    float power_peak_w;      /* Highest absolute power in the same window. */
    float motor_temperature_c;
    float driver_temperature_c;
    ICM20948_RawData imu;
    float vibration_rms_g;
    float vibration_peak_g;
    DS3231M_DateTime clock;
    SensorReadingStatus bus_voltage_status;
    SensorReadingStatus current_status;
    SensorReadingStatus power_status;
    SensorReadingStatus motor_temperature_status;
    SensorReadingStatus driver_temperature_status;
    SensorReadingStatus imu_status;
    SensorReadingStatus vibration_status;
    SensorReadingStatus clock_status;
} SensorSnapshot;

/* Call after kernel initialization and before starting the scheduler. */
bool SensorTask_Create(void);

/* Copy the latest snapshot from task context without waiting or consuming it.
 * Returns false until the first publication. Check validity and age per reading. */
bool SensorTask_ReadLatest(SensorSnapshot *snapshot);
bool SensorTask_RequestSetClock(const DS3231M_DateTime *time);

#endif
