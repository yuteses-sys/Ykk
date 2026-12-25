#include "sensor_task.h"

#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"

#include "bsp_ds18b20.h"
#include "bsp_ina226.h"
#include "main.h"

#include <math.h>

enum
{
    SENSOR_TASK_STACK_WORDS = 384U,
    SENSOR_TASK_PRIORITY = tskIDLE_PRIORITY + 1U,
    SENSOR_POLL_MS = 1U,
    POWER_SAMPLE_MS = 10U,
    IMU_ADDRESS = 0x69U,
    IMU_ACCEL_RANGE_4G = 1U,
    IMU_POWER_UP_MS = 100U,
    IMU_SAMPLE_MS = 10U,
    IMU_RETRY_MS = 1000U,
    CLOCK_SAMPLE_MS = 1000U,
    TEMPERATURE_SAMPLE_MS = 1000U,
    WINDOW_SAMPLES = 16U,
    MAX_SAMPLE_GAP_MS = 25U
};

static const float accel_counts_per_g = 8192.0f;
static const float baseline_motion_limit_g = 0.05f;

typedef struct
{
    GPIO_TypeDef *port;
    uint16_t pin;
    uint32_t next_start_ms;
    uint32_t ready_ms;
    bool converting;
} TemperatureProbe;

typedef struct
{
    float values[WINDOW_SAMPLES];
    unsigned count;
    unsigned next;
    uint32_t last_ms;
} SampleWindow;

typedef struct
{
    SampleWindow current;
    SampleWindow voltage;
    SampleWindow power;
} PowerWindows;

typedef struct
{
    float x;
    float y;
    float z;
} Acceleration;

typedef struct
{
    Acceleration reference;
    Acceleration baseline;
    unsigned baseline_samples;
    uint32_t baseline_sampled_ms;
    SampleWindow energy;
} VibrationWindow;

static QueueHandle_t sensor_snapshot_queue;
static QueueHandle_t clock_request_queue;

static bool IsDue(uint32_t now_ms, uint32_t deadline_ms)
{
    /* All deadlines are less than half a HAL tick-counter wrap away. */
    return (now_ms - deadline_ms) < (UINT32_MAX / 2U + 1U);
}

static uint32_t NextDeadline(uint32_t now_ms, uint32_t deadline_ms, uint32_t period_ms)
{
    /* Keep the phase and skip slots missed during a slow bus transaction. */
    return now_ms + period_ms - (now_ms - deadline_ms) % period_ms;
}

static void SetReadingStatus(SensorReadingStatus *reading, HAL_StatusTypeDef status)
{
    reading->status = status;
    reading->valid = status == HAL_OK;
    if (reading->valid)
    {
        reading->sampled_ms = HAL_GetTick();
    }
}

static void ResetWindow(SampleWindow *window)
{
    window->count = 0U;
    window->next = 0U;
}

static void PushSample(SampleWindow *window, float value, uint32_t now_ms,
                       float *mean, float *peak)
{
    if (window->count != 0U && now_ms - window->last_ms > MAX_SAMPLE_GAP_MS)
    {
        ResetWindow(window);
    }
    window->last_ms = now_ms;
    window->values[window->next] = value;
    window->next = (window->next + 1U) % WINDOW_SAMPLES;
    if (window->count < WINDOW_SAMPLES)
    {
        ++window->count;
    }

    float sum = 0.0f;
    float maximum = 0.0f;
    for (unsigned index = 0U; index < window->count; ++index)
    {
        const float sample = window->values[index];
        const float magnitude = fabsf(sample);
        sum += sample;
        if (magnitude > maximum)
        {
            maximum = magnitude;
        }
    }
    *mean = sum / (float)window->count;
    *peak = maximum;
}

static void UpdateWindow(SampleWindow *window, const SensorReadingStatus *reading,
                         float value, float *mean, float *peak)
{
    if (reading->valid)
    {
        PushSample(window, value, reading->sampled_ms, mean, peak);
    }
    else
    {
        ResetWindow(window);
    }
}

static void SamplePower(SensorSnapshot *snapshot, PowerWindows *windows)
{
    HAL_StatusTypeDef status = INA226_ReadCurrent(&snapshot->current_a);
    if (status == HAL_OK && !isfinite(snapshot->current_a))
    {
        status = HAL_ERROR;
    }
    SetReadingStatus(&snapshot->current_status, status);
    UpdateWindow(&windows->current, &snapshot->current_status, fabsf(snapshot->current_a),
                 &snapshot->current_average_a, &snapshot->current_peak_a);

    status = INA226_ReadBusVoltage(&snapshot->bus_voltage_v);
    if (status == HAL_OK && (!isfinite(snapshot->bus_voltage_v) || snapshot->bus_voltage_v < 0.0f))
    {
        status = HAL_ERROR;
    }
    SetReadingStatus(&snapshot->bus_voltage_status, status);
    UpdateWindow(&windows->voltage, &snapshot->bus_voltage_status, snapshot->bus_voltage_v,
                 &snapshot->voltage_average_v, &snapshot->voltage_peak_v);

    if (!snapshot->current_status.valid)
    {
        status = snapshot->current_status.status;
    }
    if (status == HAL_OK)
    {
        const float power = snapshot->bus_voltage_v * snapshot->current_a;
        if (isfinite(power))
        {
            snapshot->power_w = power;
        }
        else
        {
            status = HAL_ERROR;
        }
    }
    SetReadingStatus(&snapshot->power_status, status);
    UpdateWindow(&windows->power, &snapshot->power_status, snapshot->power_w,
                 &snapshot->power_average_w, &snapshot->power_peak_w);
}

static float MagnitudeSquared(Acceleration vector)
{
    return vector.x * vector.x + vector.y * vector.y + vector.z * vector.z;
}

static Acceleration Difference(Acceleration current, Acceleration reference)
{
    return (Acceleration){current.x - reference.x, current.y - reference.y,
                          current.z - reference.z};
}

static void AddBaselineSample(VibrationWindow *vibration, Acceleration sample, uint32_t now_ms)
{
    /* Establish gravity and zero offset while the mounted sensor is stationary. */
    const float magnitude_squared = MagnitudeSquared(sample);
    if (magnitude_squared < 0.85f * 0.85f || magnitude_squared > 1.15f * 1.15f)
    {
        vibration->baseline_samples = 0U;
        return;
    }
    if (vibration->baseline_samples == 0U ||
        now_ms - vibration->baseline_sampled_ms > MAX_SAMPLE_GAP_MS ||
        MagnitudeSquared(Difference(sample, vibration->reference)) >
            baseline_motion_limit_g * baseline_motion_limit_g)
    {
        vibration->reference = sample;
        vibration->baseline = sample;
        vibration->baseline_samples = 0U;
    }
    vibration->baseline_sampled_ms = now_ms;
    ++vibration->baseline_samples;
    const Acceleration residual = Difference(sample, vibration->baseline);
    const float weight = 1.0f / (float)vibration->baseline_samples;
    vibration->baseline.x += residual.x * weight;
    vibration->baseline.y += residual.y * weight;
    vibration->baseline.z += residual.z * weight;
}

static bool AxisClipped(int16_t sample)
{
    return sample == INT16_MIN || sample == INT16_MAX;
}

static void SampleVibration(SensorSnapshot *snapshot, VibrationWindow *vibration)
{
    const ICM20948_RawData *imu = &snapshot->imu;
    if (AxisClipped(imu->accel_x) || AxisClipped(imu->accel_y) || AxisClipped(imu->accel_z) ||
        (imu->accel_x == 0 && imu->accel_y == 0 && imu->accel_z == 0 &&
         imu->gyro_x == 0 && imu->gyro_y == 0 && imu->gyro_z == 0))
    {
        ResetWindow(&vibration->energy);
        vibration->baseline_samples = 0U;
        SetReadingStatus(&snapshot->vibration_status, HAL_ERROR);
        return;
    }

    const Acceleration sample = {imu->accel_x / accel_counts_per_g,
                                 imu->accel_y / accel_counts_per_g,
                                 imu->accel_z / accel_counts_per_g};
    const uint32_t now_ms = snapshot->imu_status.sampled_ms;
    if (vibration->baseline_samples < WINDOW_SAMPLES)
    {
        AddBaselineSample(vibration, sample, now_ms);
        SetReadingStatus(&snapshot->vibration_status, HAL_BUSY);
        return;
    }

    const float energy = MagnitudeSquared(Difference(sample, vibration->baseline));
    float mean_energy;
    float peak_energy;
    PushSample(&vibration->energy, energy, now_ms, &mean_energy, &peak_energy);
    if (vibration->energy.count < WINDOW_SAMPLES)
    {
        SetReadingStatus(&snapshot->vibration_status, HAL_BUSY);
        return;
    }
    snapshot->vibration_rms_g = sqrtf(mean_energy);
    snapshot->vibration_peak_g = sqrtf(peak_energy);
    SetReadingStatus(&snapshot->vibration_status, HAL_OK);
}

static bool SampleTemperature(TemperatureProbe *probe, float *temperature,
                              SensorReadingStatus *reading)
{
    const uint32_t now_ms = HAL_GetTick();
    if (probe->converting)
    {
        if (!IsDue(now_ms, probe->ready_ms))
        {
            return false;
        }
        HAL_StatusTypeDef status = DS18B20_ReadTemperature(probe->port, probe->pin, temperature);
        if (status == HAL_OK && (!isfinite(*temperature) || *temperature < -55.0f ||
                                 *temperature > 125.0f))
        {
            status = HAL_ERROR;
        }
        probe->converting = false;
        SetReadingStatus(reading, status);
        return true;
    }

    if (!IsDue(now_ms, probe->next_start_ms))
    {
        return false;
    }
    probe->next_start_ms = NextDeadline(now_ms, probe->next_start_ms, TEMPERATURE_SAMPLE_MS);
    const HAL_StatusTypeDef status = DS18B20_StartConversion(probe->port, probe->pin);
    if (status != HAL_OK)
    {
        SetReadingStatus(reading, status);
        return true;
    }

    /* Round up by one HAL tick to cover a start just before a tick interrupt. */
    probe->ready_ms = HAL_GetTick() + DS18B20_CONVERSION_TIME_MS + 1U;
    probe->converting = true;
    return false;
}

static void StartSensorTask(void *argument)
{
    (void)argument;
    SensorSnapshot snapshot = {
        .bus_voltage_status = {.status = HAL_BUSY},
        .current_status = {.status = HAL_BUSY},
        .power_status = {.status = HAL_BUSY},
        .motor_temperature_status = {.status = HAL_BUSY},
        .driver_temperature_status = {.status = HAL_BUSY},
        .imu_status = {.status = HAL_BUSY},
        .vibration_status = {.status = HAL_BUSY},
        .clock_status = {.status = HAL_BUSY},
    };
    PowerWindows power = {.current = {.count = 0U}};
    VibrationWindow vibration = {.baseline_samples = 0U};
    const uint32_t started_ms = HAL_GetTick();
    uint32_t next_power_ms = started_ms;
    uint32_t next_imu_ms = started_ms + IMU_POWER_UP_MS;
    uint32_t next_clock_ms = started_ms;
    bool imu_ready = false;
    TemperatureProbe motor_probe = {
        .port = TEMP_MOTOR_DQ_GPIO_Port,
        .pin = TEMP_MOTOR_DQ_Pin,
        .next_start_ms = started_ms,
    };
    TemperatureProbe driver_probe = {
        .port = TEMP_DRIVER_DQ_GPIO_Port,
        .pin = TEMP_DRIVER_DQ_Pin,
        .next_start_ms = started_ms + TEMPERATURE_SAMPLE_MS / 2U,
    };

    for (;;)
    {
        bool updated = false;
        const uint32_t now_ms = HAL_GetTick();
        if (IsDue(now_ms, next_power_ms))
        {
            next_power_ms = NextDeadline(now_ms, next_power_ms, POWER_SAMPLE_MS);
            SamplePower(&snapshot, &power);
            xQueueOverwrite(sensor_snapshot_queue, &snapshot);
        }

        const uint32_t imu_now_ms = HAL_GetTick();
        if (IsDue(imu_now_ms, next_imu_ms))
        {
            HAL_StatusTypeDef status = HAL_OK;
            if (!imu_ready)
            {
                status = ICM20948_Init(IMU_ADDRESS);
                if (status == HAL_OK)
                {
                    status = ICM20948_SetAccelRange(IMU_ADDRESS, IMU_ACCEL_RANGE_4G);
                }
            }
            if (status == HAL_OK)
            {
                status = ICM20948_ReadRaw(IMU_ADDRESS, &snapshot.imu);
            }
            SetReadingStatus(&snapshot.imu_status, status);
            imu_ready = status == HAL_OK;
            if (imu_ready)
            {
                SampleVibration(&snapshot, &vibration);
                next_imu_ms = NextDeadline(HAL_GetTick(), next_imu_ms, IMU_SAMPLE_MS);
            }
            else
            {
                ResetWindow(&vibration.energy);
                vibration.baseline_samples = 0U;
                SetReadingStatus(&snapshot.vibration_status, status);
                next_imu_ms = HAL_GetTick() + IMU_RETRY_MS;
            }
            updated = true;
        }

        DS3231M_DateTime new_time;
        const uint32_t clock_now_ms = HAL_GetTick();
        if (xQueueReceive(clock_request_queue, &new_time, 0U) == pdPASS)
        {
            HAL_StatusTypeDef status = DS3231M_SetDateTime(&new_time);
            if (status == HAL_OK) status = DS3231M_ReadDateTime(&snapshot.clock);
            SetReadingStatus(&snapshot.clock_status, status);
            next_clock_ms = clock_now_ms + CLOCK_SAMPLE_MS;
            updated = true;
        }
        else if (IsDue(clock_now_ms, next_clock_ms))
        {
            next_clock_ms = NextDeadline(clock_now_ms, next_clock_ms, CLOCK_SAMPLE_MS);
            SetReadingStatus(&snapshot.clock_status, DS3231M_ReadDateTime(&snapshot.clock));
            updated = true;
        }

        /* Poll each probe independently so a failed probe cannot skip the other. */
        const bool motor_updated = SampleTemperature(&motor_probe, &snapshot.motor_temperature_c,
                                                     &snapshot.motor_temperature_status);
        const bool driver_updated = SampleTemperature(&driver_probe, &snapshot.driver_temperature_c,
                                                      &snapshot.driver_temperature_status);
        if (updated || motor_updated || driver_updated)
        {
            xQueueOverwrite(sensor_snapshot_queue, &snapshot);
        }
        vTaskDelay(pdMS_TO_TICKS(SENSOR_POLL_MS));
    }
}

bool SensorTask_Create(void)
{
    sensor_snapshot_queue = xQueueCreate(1U, sizeof(SensorSnapshot));
    clock_request_queue = xQueueCreate(1U, sizeof(DS3231M_DateTime));
    if (sensor_snapshot_queue != NULL && clock_request_queue != NULL &&
        xTaskCreate(StartSensorTask, "Sensors", SENSOR_TASK_STACK_WORDS,
                    NULL, SENSOR_TASK_PRIORITY, NULL) == pdPASS) return true;

    if (sensor_snapshot_queue != NULL) vQueueDelete(sensor_snapshot_queue);
    if (clock_request_queue != NULL) vQueueDelete(clock_request_queue);
    sensor_snapshot_queue = NULL;
    clock_request_queue = NULL;
    return false;
}

bool SensorTask_ReadLatest(SensorSnapshot *snapshot)
{
    return snapshot != NULL && sensor_snapshot_queue != NULL &&
           xQueuePeek(sensor_snapshot_queue, snapshot, 0U) == pdPASS;
}

bool SensorTask_RequestSetClock(const DS3231M_DateTime *time)
{
    return time != NULL && clock_request_queue != NULL &&
           xQueueOverwrite(clock_request_queue, time) == pdPASS;
}
