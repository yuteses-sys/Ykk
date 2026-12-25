#include "storage_task.h"

#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"
#include "bsp_w25q64.h"
#include "modbus_rtu.h"
#include "motor_speed_task.h"
#include "sensor_task.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

enum
{
    STORAGE_STACK_WORDS = 384U,
    STORAGE_POLL_MS = 20U,
    STORAGE_RETRY_MS = 1000U,
    STORAGE_SETTINGS_BASE = W25Q64_CAPACITY_BYTES - 4U * W25Q64_SECTOR_SIZE,
    STORAGE_FAULT_BASE = W25Q64_CAPACITY_BYTES - 2U * W25Q64_SECTOR_SIZE,
    STORAGE_RECORD_SIZE = 64U,
    STORAGE_SLOTS = W25Q64_SECTOR_SIZE / STORAGE_RECORD_SIZE,
    STORAGE_COMMITTED = 0xC35AU,
    STORAGE_FAST_MAX_AGE_MS = 150U,
    STORAGE_TEMP_MAX_AGE_MS = 2200U,
    STORAGE_CLOCK_MAX_AGE_MS = 1500U
};

/* Format version is part of the independent journal magic values. */
#define SETTINGS_MAGIC UINT32_C(0x59504D01)
#define FAULT_MAGIC    UINT32_C(0x59464C01)

typedef union
{
    StorageSettings settings;
    StorageFault fault;
    uint8_t reserved[52];
} RecordPayload;

typedef struct
{
    uint32_t magic;
    uint32_t sequence;
    RecordPayload payload;
    uint16_t crc;
    uint16_t commit;
} FlashRecord;

typedef char CheckRecordSize[(sizeof(FlashRecord) == STORAGE_RECORD_SIZE &&
                              offsetof(FlashRecord, commit) == 62U) ? 1 : -1];

typedef struct
{
    uint32_t base;
    uint32_t magic;
    uint32_t sequence;
    uint8_t sector;
    uint8_t next_slot;
} Journal;

typedef struct
{
    uint32_t sequence;
    StorageFault fault;
} FaultEntry;

static QueueHandle_t settings_queue;
static QueueHandle_t fault_queue;
static StorageStatus published;
static StorageFault recent_faults[STORAGE_FAULT_HISTORY];

static bool SettingsValid(const StorageSettings *value)
{
    return value != NULL && value->target_cps >= MOTOR_TARGET_MIN_CPS &&
           value->target_cps <= MOTOR_TARGET_MAX_CPS && value->reverse <= 1U;
}

static bool SequenceNewer(uint32_t candidate, uint32_t reference)
{
    const uint32_t delta = candidate - reference;
    return delta != 0U && delta < UINT32_C(0x80000000);
}

static uint32_t SlotAddress(const Journal *journal, unsigned sector, unsigned slot)
{
    return journal->base + sector * W25Q64_SECTOR_SIZE + slot * STORAGE_RECORD_SIZE;
}

static bool IsBlank(const FlashRecord *record)
{
    const uint8_t *bytes = (const uint8_t *)record;
    for (size_t index = 0; index < sizeof(*record); ++index)
    {
        if (bytes[index] != UINT8_MAX) return false;
    }
    return true;
}

static bool RecordValid(const Journal *journal, const FlashRecord *record)
{
    return record->magic == journal->magic && record->commit == STORAGE_COMMITTED &&
           record->crc == Modbus_Crc16((const uint8_t *)record, offsetof(FlashRecord, crc));
}

static void InsertFault(FaultEntry faults[STORAGE_FAULT_HISTORY], uint8_t *count,
                        const FlashRecord *record)
{
    uint8_t index = 0U;
    while (index < *count && SequenceNewer(faults[index].sequence, record->sequence)) ++index;
    if (index == STORAGE_FAULT_HISTORY ||
        (index < *count && faults[index].sequence == record->sequence)) return;

    if (*count < STORAGE_FAULT_HISTORY) ++*count;
    for (uint8_t move = *count - 1U; move > index; --move) faults[move] = faults[move - 1U];
    faults[index].sequence = record->sequence;
    faults[index].fault = record->payload.fault;
}

static bool ScanJournal(Journal *journal, FlashRecord *latest, bool *found,
                        FaultEntry *faults, uint8_t *fault_count)
{
    uint8_t next_slot[2] = {0U, 0U};
    *found = false;
    for (unsigned sector = 0U; sector < 2U; ++sector)
    {
        for (unsigned slot = 0U; slot < STORAGE_SLOTS; ++slot)
        {
            FlashRecord record;
            if (W25Q64_ReadData(SlotAddress(journal, sector, slot), (uint8_t *)&record,
                                sizeof(record)) != HAL_OK) return false;
            if (!IsBlank(&record)) next_slot[sector] = (uint8_t)(slot + 1U);
            if (!RecordValid(journal, &record)) continue;

            if (faults != NULL) InsertFault(faults, fault_count, &record);
            if (!*found || SequenceNewer(record.sequence, latest->sequence))
            {
                *found = true;
                *latest = record;
                journal->sector = (uint8_t)sector;
            }
        }
    }
    if (!*found) journal->sector = 0U;
    journal->sequence = *found ? latest->sequence : 0U;
    journal->next_slot = next_slot[journal->sector];
    return true;
}

static bool AppendRecord(Journal *journal, const RecordPayload *payload)
{
    if (journal->next_slot >= STORAGE_SLOTS)
    {
        const uint8_t next_sector = journal->sector ^ 1U;
        /* The other sector holds the last committed record until this write succeeds. */
        if (W25Q64_EraseSector4K(SlotAddress(journal, next_sector, 0U)) != HAL_OK) return false;
        journal->sector = next_sector;
        journal->next_slot = 0U;
    }

    FlashRecord record = {.magic = journal->magic, .sequence = journal->sequence + 1U,
                          .payload = *payload, .commit = UINT16_MAX};
    record.crc = Modbus_Crc16((const uint8_t *)&record, offsetof(FlashRecord, crc));
    const uint32_t address = SlotAddress(journal, journal->sector, journal->next_slot);
    if (W25Q64_PageProgram(address, (const uint8_t *)&record, offsetof(FlashRecord, commit)) != HAL_OK)
    {
        return false;
    }
    const uint16_t marker = STORAGE_COMMITTED;
    if (W25Q64_PageProgram(address + offsetof(FlashRecord, commit),
                           (const uint8_t *)&marker, sizeof(marker)) != HAL_OK) return false;

    journal->sequence = record.sequence;
    ++journal->next_slot;
    return true;
}

static void SetAvailable(bool available)
{
    taskENTER_CRITICAL();
    published.available = available;
    taskEXIT_CRITICAL();
}

static bool LoadJournals(Journal *settings, Journal *faults)
{
    FlashRecord saved;
    FlashRecord latest;
    bool settings_found;
    bool fault_found;
    FaultEntry history[STORAGE_FAULT_HISTORY];
    uint8_t count = 0U;
    uint8_t jedec[W25Q64_JEDEC_ID_SIZE];
    if (W25Q64_ReadJedecId(jedec) != HAL_OK || jedec[0] != 0xEFU || jedec[2] != 0x17U ||
        W25Q64_WaitReady(500U) != HAL_OK ||
        !ScanJournal(settings, &saved, &settings_found, NULL, NULL) ||
        !ScanJournal(faults, &latest, &fault_found, history, &count)) return false;

    taskENTER_CRITICAL();
    published.settings_valid = settings_found && SettingsValid(&saved.payload.settings);
    if (published.settings_valid) published.settings = saved.payload.settings;
    for (uint8_t index = 0U; index < count; ++index) recent_faults[index] = history[index].fault;
    published.fault_count = count;
    published.available = true;
    taskEXIT_CRITICAL();
    return true;
}

static void PublishFault(const StorageFault *fault)
{
    taskENTER_CRITICAL();
    if (published.fault_count < STORAGE_FAULT_HISTORY) ++published.fault_count;
    for (uint8_t index = published.fault_count - 1U; index > 0U; --index)
    {
        recent_faults[index] = recent_faults[index - 1U];
    }
    recent_faults[0] = *fault;
    taskEXIT_CRITICAL();
}

static void StartStorageTask(void *argument)
{
    (void)argument;
    Journal settings = {.base = STORAGE_SETTINGS_BASE, .magic = SETTINGS_MAGIC};
    Journal faults = {.base = STORAGE_FAULT_BASE, .magic = FAULT_MAGIC};
    StorageSettings setting = {0};
    StorageFault fault = {0};
    bool ready = false;
    bool pending_setting = false;
    bool pending_fault = false;
    bool fault_write_attempted = false;
    uint32_t attempted_sequence = 0U;
    for (;;)
    {
        if (!ready)
        {
            ready = LoadJournals(&settings, &faults);
            if (!ready)
            {
                vTaskDelay(pdMS_TO_TICKS(STORAGE_RETRY_MS));
                continue;
            }
        }

        if (!pending_fault) pending_fault = xQueueReceive(fault_queue, &fault, 0U) == pdPASS;
        if (pending_fault)
        {
            /* A previous commit can succeed even though its readback failed. */
            if (!fault_write_attempted || faults.sequence != attempted_sequence)
            {
                RecordPayload payload = {.reserved = {0}};
                payload.fault = fault;
                fault_write_attempted = true;
                attempted_sequence = faults.sequence + 1U;
                ready = AppendRecord(&faults, &payload);
                if (ready) PublishFault(&fault);
            }
            if (ready)
            {
                pending_fault = false;
                fault_write_attempted = false;
            }
        }

        if (xQueueReceive(settings_queue, &setting, 0U) == pdPASS) pending_setting = true;
        if (ready && pending_setting)
        {
            const bool unchanged = published.settings_valid &&
                                   published.settings.target_cps == setting.target_cps &&
                                   published.settings.reverse == setting.reverse;
            RecordPayload payload = {.reserved = {0}};
            payload.settings = setting;
            ready = unchanged || AppendRecord(&settings, &payload);
            if (ready)
            {
                taskENTER_CRITICAL();
                published.settings = setting;
                published.settings_valid = true;
                taskEXIT_CRITICAL();
                pending_setting = false;
            }
        }

        if (!ready) SetAvailable(false);
        vTaskDelay(pdMS_TO_TICKS(ready ? STORAGE_POLL_MS : STORAGE_RETRY_MS));
    }
}

static bool Fresh(const SensorReadingStatus *value, uint32_t now, uint32_t age)
{
    return value->valid && now - value->sampled_ms <= age;
}

static int16_t SignedWord(float value)
{
    if (!isfinite(value)) return 0;
    return (int16_t)lroundf(fminf(fmaxf(value, INT16_MIN), INT16_MAX));
}

static uint16_t UnsignedWord(float value)
{
    if (!isfinite(value)) return 0U;
    return (uint16_t)lroundf(fminf(fmaxf(value, 0.0f), UINT16_MAX));
}

static void CaptureSensors(StorageFault *event)
{
    SensorSnapshot data;
    if (!SensorTask_ReadLatest(&data)) return;
    const uint32_t now = HAL_GetTick();
    if (Fresh(&data.clock_status, now, STORAGE_CLOCK_MAX_AGE_MS) && !data.clock.oscillator_stopped)
    {
        event->time = data.clock;
        event->valid |= STORAGE_HAS_CLOCK;
    }
    if (Fresh(&data.bus_voltage_status, now, STORAGE_FAST_MAX_AGE_MS))
    {
        event->voltage_mv = UnsignedWord(data.bus_voltage_v * 1000.0f);
        event->valid |= STORAGE_HAS_VOLTAGE;
    }
    if (Fresh(&data.current_status, now, STORAGE_FAST_MAX_AGE_MS))
    {
        event->current_ma = SignedWord(data.current_a * 1000.0f);
        event->valid |= STORAGE_HAS_CURRENT;
    }
    if (Fresh(&data.motor_temperature_status, now, STORAGE_TEMP_MAX_AGE_MS))
    {
        event->motor_temp_centi = SignedWord(data.motor_temperature_c * 100.0f);
        event->valid |= STORAGE_HAS_MOTOR_TEMP;
    }
    if (Fresh(&data.driver_temperature_status, now, STORAGE_TEMP_MAX_AGE_MS))
    {
        event->driver_temp_centi = SignedWord(data.driver_temperature_c * 100.0f);
        event->valid |= STORAGE_HAS_DRIVER_TEMP;
    }
    if (Fresh(&data.vibration_status, now, STORAGE_FAST_MAX_AGE_MS))
    {
        event->vibration_rms_mg = UnsignedWord(data.vibration_rms_g * 1000.0f);
        event->vibration_peak_mg = UnsignedWord(data.vibration_peak_g * 1000.0f);
        event->valid |= STORAGE_HAS_VIBRATION;
    }
}

void StorageTask_LogFault(uint8_t fault, float speed_cps, uint16_t target_cps, int16_t duty_permille)
{
    StorageFault event = {.fault = fault, .uptime_ms = HAL_GetTick(),
                          .speed_cps = SignedWord(speed_cps), .target_cps = target_cps,
                          .duty_permille = duty_permille};
    CaptureSensors(&event);
    if (xQueueSend(fault_queue, &event, 0U) != pdPASS)
    {
        taskENTER_CRITICAL();
        published.fault_lost = true;
        taskEXIT_CRITICAL();
    }
}

bool StorageTask_SaveSettings(const StorageSettings *settings)
{
    return SettingsValid(settings) && xQueueOverwrite(settings_queue, settings) == pdPASS;
}

void StorageTask_ReadStatus(StorageStatus *status)
{
    taskENTER_CRITICAL();
    *status = published;
    taskEXIT_CRITICAL();
}

bool StorageTask_ReadFault(uint8_t newest_index, StorageFault *fault)
{
    taskENTER_CRITICAL();
    const bool valid = newest_index < published.fault_count;
    if (valid) *fault = recent_faults[newest_index];
    taskEXIT_CRITICAL();
    return valid;
}

bool StorageTask_Create(void)
{
    settings_queue = xQueueCreate(1U, sizeof(StorageSettings));
    fault_queue = xQueueCreate(STORAGE_FAULT_HISTORY, sizeof(StorageFault));
    if (settings_queue != NULL && fault_queue != NULL &&
        xTaskCreate(StartStorageTask, "Storage", STORAGE_STACK_WORDS, NULL,
                    tskIDLE_PRIORITY, NULL) == pdPASS) return true;

    if (settings_queue != NULL) vQueueDelete(settings_queue);
    if (fault_queue != NULL) vQueueDelete(fault_queue);
    settings_queue = NULL;
    fault_queue = NULL;
    return false;
}
