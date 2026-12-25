#ifndef STORAGE_TASK_H
#define STORAGE_TASK_H

#include <stdbool.h>
#include <stdint.h>

#include "bsp_ds3231m.h"

enum
{
    STORAGE_FAULT_HISTORY = 8U,
    STORAGE_HAS_CLOCK = 1U << 0,
    STORAGE_HAS_VOLTAGE = 1U << 1,
    STORAGE_HAS_CURRENT = 1U << 2,
    STORAGE_HAS_MOTOR_TEMP = 1U << 3,
    STORAGE_HAS_DRIVER_TEMP = 1U << 4,
    STORAGE_HAS_VIBRATION = 1U << 5
};

typedef struct
{
    uint16_t target_cps;
    uint8_t reverse;
} StorageSettings;

typedef struct
{
    uint32_t uptime_ms;
    DS3231M_DateTime time;
    uint8_t fault;
    uint8_t valid;
    int16_t speed_cps;
    uint16_t target_cps;
    int16_t duty_permille;
    uint16_t voltage_mv;
    int16_t current_ma;
    int16_t motor_temp_centi;
    int16_t driver_temp_centi;
    uint16_t vibration_rms_mg;
    uint16_t vibration_peak_mg;
} StorageFault;

typedef struct
{
    bool available;
    bool settings_valid;
    bool fault_lost;
    uint8_t fault_count;
    StorageSettings settings;
} StorageStatus;

bool StorageTask_Create(void);
bool StorageTask_SaveSettings(const StorageSettings *settings);
void StorageTask_LogFault(uint8_t fault, float speed_cps, uint16_t target_cps, int16_t duty_permille);
void StorageTask_ReadStatus(StorageStatus *status);
bool StorageTask_ReadFault(uint8_t newest_index, StorageFault *fault);

#endif
