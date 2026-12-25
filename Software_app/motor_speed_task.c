#include "motor_speed_task.h"

#include "FreeRTOS.h"
#include "task.h"
#include "bsp_buzzer.h"
#include "bsp_led.h"
#include "bsp_motor.h"
#include "iwdg.h"
#include "pid.h"
#include "sensor_task.h"
#include "storage_task.h"

#include <math.h>

enum
{
    MOTOR_SPEED_PERIOD_MS = 10U,
    MOTOR_SPEED_STACK_WORDS = 384U,
    MOTOR_SPEED_PRIORITY = tskIDLE_PRIORITY + 3U,
    MOTOR_MAX_SAMPLE_MS = 40U,
    MOTOR_POWER_MAX_AGE_MS = 150U,
    MOTOR_VIBRATION_MAX_AGE_MS = 150U,
    MOTOR_TEMPERATURE_MAX_AGE_MS = 2200U,
    MOTOR_FAST_SAMPLE_MAX_GAP_MS = 60U,
    MOTOR_NO_MOTION_MS = 500U,
    MOTOR_START_NO_MOTION_MS = 750U,
    MOTOR_STOP_QUIET_MS = 200U,
    MOTOR_SOFT_START_MS = 360U,
    MOTOR_OVERCURRENT_HOLD_MS = 30U,
    MOTOR_OVERLOAD_WARNING_MS = 400U,
    MOTOR_OVERLOAD_STOP_MS = 1800U,
    MOTOR_STALL_HOLD_MS = 250U,
    MOTOR_VIBRATION_HOLD_MS = 200U,
    MOTOR_STALL_DUTY_PERMILLE = 120U,
    MOTOR_DUTY_LIMIT_PERMILLE = 180U
};

static const float speed_limit_cps = 2000.0f;
static const float stopped_speed_cps = 25.0f;
static const float min_bus_v = 8.0f;
static const float max_bus_v = 15.0f;

/* Initial bench thresholds. Verify them at the intended load before commissioning. */
static const float current_limit_a = 0.30f;
static const float sustained_current_limit_a = 0.28f;
static const float reset_current_limit_a = 0.25f;
static const float overload_current_a = 0.20f;
static const float stall_current_a = 0.10f;
static const float stall_speed_cps = 120.0f;
static const float motor_temperature_limit_c = 55.0f;
static const float driver_temperature_limit_c = 60.0f;
static const float temperature_reset_margin_c = 5.0f;
/* Normal bench rotation stayed within 0.11 g RMS and 0.38 g peak at 600-1200 cnt/s. */
static const float vibration_rms_limit_g = 0.50f;
static const float vibration_peak_limit_g = 1.50f;

typedef enum
{
    REQUEST_NONE,
    REQUEST_RUN,
    REQUEST_SET_TARGET,
    REQUEST_STOP,
    REQUEST_RESET_FAULT
} RequestType;

typedef struct
{
    RequestType type;
    float target_cps;
    MotorDirection direction;
} MotorRequest;

typedef struct
{
    uint32_t start_ms;
    uint32_t last_ms;
    bool active;
} ConditionTimer;

typedef struct
{
    uint32_t last_motion_ms;
    uint32_t last_drive_off_ms;
    uint32_t started_ms;
    bool detected_motion;
    ConditionTimer overcurrent;
    ConditionTimer overload;
    ConditionTimer stall;
    ConditionTimer vibration;
} ProtectionState;

static MotorRequest pending_request;
static MotorControlStatus motor_status;
static bool status_available;
static bool alarm_toggle_pending;

static MotorRequest TakeRequest(void)
{
    taskENTER_CRITICAL();
    const MotorRequest request = pending_request;
    pending_request.type = REQUEST_NONE;
    taskEXIT_CRITICAL();
    return request;
}

static void PublishStatus(const MotorControlStatus *status)
{
    const uint32_t sampled_ms = HAL_GetTick();
    taskENTER_CRITICAL();
    motor_status = *status;
    motor_status.sampled_ms = sampled_ms;
    status_available = true;
    taskEXIT_CRITICAL();
}

static void StopMotor(MotorControlStatus *status, PID_Controller *pid,
                      ProtectionState *protection, MotorControlFault fault)
{
    const MotorControlStatus before = *status;
    Motor_Stop();
    protection->last_drive_off_ms = HAL_GetTick();
    PID_Reset(pid);
    status->duty_permille = 0;
    status->target_cps = 0.0f;
    status->overload_warning = false;
    if (status->fault == MOTOR_FAULT_NONE)
    {
        status->fault = fault;
    }
    status->state = status->fault == MOTOR_FAULT_NONE ? MOTOR_CONTROL_IDLE : MOTOR_CONTROL_FAULT;
    if (before.fault == MOTOR_FAULT_NONE && fault != MOTOR_FAULT_NONE)
    {
        StorageTask_LogFault((uint8_t)fault, before.speed_cps, (uint16_t)before.target_cps,
                             before.duty_permille);
    }
}

static void UpdateAlarmOutputs(MotorControlStatus *status)
{
    taskENTER_CRITICAL();
    const bool toggle = alarm_toggle_pending;
    alarm_toggle_pending = false;
    taskEXIT_CRITICAL();
    if (toggle) BSP_Buzzer_SetMuted(!BSP_Buzzer_IsMuted());
    status->alarm_muted = BSP_Buzzer_IsMuted();

    const bool faulted = status->state == MOTOR_CONTROL_FAULT;
    if (faulted)
    {
        BSP_LED_Set(BSP_LED_RUN, false);
        BSP_LED_Set(BSP_LED_WARN, false);
        BSP_LED_Set(BSP_LED_FAULT, true);
    }
    else
    {
        BSP_LED_Set(BSP_LED_FAULT, false);
        BSP_LED_Set(BSP_LED_RUN, true);
        BSP_LED_Set(BSP_LED_WARN, status->state == MOTOR_CONTROL_RUNNING && status->overload_warning);
    }

    const BSP_BuzzerMode mode = faulted && !status->alarm_muted ? BSP_BUZZER_ALARM : BSP_BUZZER_OFF;
    if (BSP_Buzzer_GetMode() != mode)
    {
        BSP_Buzzer_SetMode(mode);
    }
    BSP_Buzzer_Poll();
}

static bool ReadingIsFresh(const SensorReadingStatus *reading, uint32_t now_ms, uint32_t max_age_ms)
{
    return reading->valid && now_ms - reading->sampled_ms <= max_age_ms;
}

static bool ReadingsArePending(const SensorSnapshot *data)
{
    return data->current_status.status == HAL_BUSY || data->bus_voltage_status.status == HAL_BUSY ||
           data->motor_temperature_status.status == HAL_BUSY ||
           data->driver_temperature_status.status == HAL_BUSY ||
           data->vibration_status.status == HAL_BUSY;
}

static bool ValueInRange(float value, float minimum, float maximum)
{
    return isfinite(value) && value >= minimum && value <= maximum;
}

static MotorControlFault CheckSensors(const SensorSnapshot *data, uint32_t now_ms, bool resetting)
{
    if (!ReadingIsFresh(&data->current_status, now_ms, MOTOR_POWER_MAX_AGE_MS) ||
        !ReadingIsFresh(&data->bus_voltage_status, now_ms, MOTOR_POWER_MAX_AGE_MS) ||
        !isfinite(data->current_a) || !isfinite(data->bus_voltage_v))
    {
        return MOTOR_FAULT_POWER_SENSOR;
    }
    const float max_current_a = resetting ? reset_current_limit_a : current_limit_a;
    if (fabsf(data->current_a) >= max_current_a)
    {
        return MOTOR_FAULT_OVERCURRENT;
    }
    if (!ValueInRange(data->bus_voltage_v, min_bus_v, max_bus_v))
    {
        return MOTOR_FAULT_BUS_VOLTAGE;
    }
    if (!ValueInRange(data->current_average_a, 0.0f, 9.0f))
    {
        return MOTOR_FAULT_POWER_SENSOR;
    }
    if (!ReadingIsFresh(&data->motor_temperature_status, now_ms, MOTOR_TEMPERATURE_MAX_AGE_MS) ||
        !ReadingIsFresh(&data->driver_temperature_status, now_ms, MOTOR_TEMPERATURE_MAX_AGE_MS) ||
        !ValueInRange(data->motor_temperature_c, -55.0f, 125.0f) ||
        !ValueInRange(data->driver_temperature_c, -55.0f, 125.0f))
    {
        return MOTOR_FAULT_TEMPERATURE_SENSOR;
    }
    const float margin_c = resetting ? temperature_reset_margin_c : 0.0f;
    if (data->motor_temperature_c >= motor_temperature_limit_c - margin_c)
    {
        return MOTOR_FAULT_MOTOR_OVERTEMP;
    }
    if (data->driver_temperature_c >= driver_temperature_limit_c - margin_c)
    {
        return MOTOR_FAULT_DRIVER_OVERTEMP;
    }
    if (!ReadingIsFresh(&data->imu_status, now_ms, MOTOR_VIBRATION_MAX_AGE_MS) ||
        !ReadingIsFresh(&data->vibration_status, now_ms, MOTOR_VIBRATION_MAX_AGE_MS) ||
        !ValueInRange(data->vibration_peak_g, 0.0f, 14.0f) ||
        !ValueInRange(data->vibration_rms_g, 0.0f, data->vibration_peak_g + 0.001f))
    {
        return MOTOR_FAULT_VIBRATION_SENSOR;
    }
    return MOTOR_FAULT_NONE;
}

static bool VibrationExceedsLimits(const SensorSnapshot *data)
{
    return data->vibration_rms_g >= vibration_rms_limit_g &&
           data->vibration_peak_g >= vibration_peak_limit_g;
}

static uint32_t ConditionDuration(ConditionTimer *timer, bool present, uint32_t sample_ms)
{
    if (!present)
    {
        timer->active = false;
        return 0U;
    }
    if (!timer->active || sample_ms - timer->last_ms > MOTOR_FAST_SAMPLE_MAX_GAP_MS)
    {
        timer->active = true;
        timer->start_ms = sample_ms;
    }
    timer->last_ms = sample_ms;
    return sample_ms - timer->start_ms;
}

static MotorControlFault CheckRunningProtection(MotorControlStatus *status,
                                               ProtectionState *protection,
                                               const SensorSnapshot *data)
{
    const float current_a = fabsf(data->current_a);
    const uint32_t current_ms = data->current_status.sampled_ms;
    if (ConditionDuration(&protection->overcurrent, current_a >= sustained_current_limit_a,
                          current_ms) >= MOTOR_OVERCURRENT_HOLD_MS)
    {
        return MOTOR_FAULT_OVERCURRENT;
    }
    const bool stalled = fabsf((float)status->duty_permille) >= MOTOR_STALL_DUTY_PERMILLE &&
                         current_a >= stall_current_a && fabsf(status->speed_cps) <= stall_speed_cps;
    if (ConditionDuration(&protection->stall, stalled, current_ms) >= MOTOR_STALL_HOLD_MS)
    {
        return MOTOR_FAULT_STALL;
    }
    const uint32_t overload_ms = ConditionDuration(&protection->overload,
                                                  data->current_average_a >= overload_current_a,
                                                  current_ms);
    status->overload_warning = overload_ms >= MOTOR_OVERLOAD_WARNING_MS;
    if (overload_ms >= MOTOR_OVERLOAD_STOP_MS)
    {
        return MOTOR_FAULT_OVERLOAD;
    }
    if (ConditionDuration(&protection->vibration, VibrationExceedsLimits(data),
                          data->vibration_status.sampled_ms) >= MOTOR_VIBRATION_HOLD_MS)
    {
        return MOTOR_FAULT_VIBRATION;
    }
    return MOTOR_FAULT_NONE;
}

static bool CanResetFault(const MotorControlStatus *status, const SensorSnapshot *data, uint32_t now_ms)
{
    if (status->fault == MOTOR_FAULT_INITIALIZATION || fabsf(status->speed_cps) > stopped_speed_cps ||
        CheckSensors(data, now_ms, true) != MOTOR_FAULT_NONE ||
        data->current_average_a >= overload_current_a)
    {
        return false;
    }
    return data->vibration_rms_g < vibration_rms_limit_g &&
           data->vibration_peak_g < vibration_peak_limit_g;
}

static bool ReadyToStart(const MotorControlStatus *status, const ProtectionState *protection,
                         uint32_t now_ms)
{
    return fabsf(status->speed_cps) <= stopped_speed_cps &&
           now_ms - protection->last_drive_off_ms >= MOTOR_STOP_QUIET_MS &&
           now_ms - protection->last_motion_ms >= MOTOR_STOP_QUIET_MS;
}

static void UpdateMotor(MotorControlStatus *status, PID_Controller *pid,
                        ProtectionState *protection, int32_t delta_count, TickType_t elapsed)
{
    const MotorRequest request = TakeRequest();
    const bool running = status->state == MOTOR_CONTROL_RUNNING;
    const bool starting = status->state == MOTOR_CONTROL_IDLE && request.type == REQUEST_RUN;
    const bool resetting = status->state == MOTOR_CONTROL_FAULT && request.type == REQUEST_RESET_FAULT;
    const uint32_t now_ms = HAL_GetTick();
    if (delta_count != 0)
    {
        protection->last_motion_ms = now_ms;
        if (running) protection->detected_motion = true;
    }
    if (!running && !starting && !resetting)
    {
        return;
    }

    SensorSnapshot data;
    const bool sampled = SensorTask_ReadLatest(&data);
    if (resetting)
    {
        if (sampled && CanResetFault(status, &data, now_ms))
        {
            status->fault = MOTOR_FAULT_NONE;
            status->state = MOTOR_CONTROL_IDLE;
        }
        return;
    }
    /* An early request does not arm the motor or latch a fault while sensors initialize. */
    if (starting && (!sampled || ReadingsArePending(&data)))
    {
        return;
    }

    MotorControlFault fault = sampled ? CheckSensors(&data, now_ms, false) : MOTOR_FAULT_POWER_SENSOR;
    if (fault == MOTOR_FAULT_NONE && running && elapsed > pdMS_TO_TICKS(MOTOR_MAX_SAMPLE_MS))
    {
        fault = MOTOR_FAULT_TIMING;
    }
    if (fault != MOTOR_FAULT_NONE || request.type == REQUEST_STOP)
    {
        StopMotor(status, pid, protection, fault);
        return;
    }

    if (starting)
    {
        if (!ReadyToStart(status, protection, now_ms))
        {
            return;
        }
        if (fabsf(data.current_a) >= sustained_current_limit_a ||
            data.current_average_a >= overload_current_a || VibrationExceedsLimits(&data))
        {
            return;
        }
        PID_Reset(pid);
        pid->output_max = 0.0f;
        status->state = MOTOR_CONTROL_RUNNING;
        status->direction = request.direction;
        *protection = (ProtectionState){.last_motion_ms = now_ms, .started_ms = now_ms};
    }
    if (request.type == REQUEST_RUN || request.type == REQUEST_SET_TARGET)
    {
        status->target_cps = request.target_cps;
    }
    if (fabsf(status->speed_cps) > speed_limit_cps)
    {
        StopMotor(status, pid, protection, MOTOR_FAULT_OVERSPEED);
        return;
    }
    const float feedback_cps = status->speed_cps * (float)status->direction;
    if (feedback_cps < -stopped_speed_cps)
    {
        StopMotor(status, pid, protection, MOTOR_FAULT_ENCODER);
        return;
    }
    fault = CheckRunningProtection(status, protection, &data);
    const uint32_t motion_timeout = protection->detected_motion ? MOTOR_NO_MOTION_MS :
                                                                    MOTOR_START_NO_MOTION_MS;
    if (fault == MOTOR_FAULT_NONE && now_ms - protection->last_motion_ms >= motion_timeout)
    {
        fault = MOTOR_FAULT_ENCODER;
    }
    if (fault != MOTOR_FAULT_NONE)
    {
        StopMotor(status, pid, protection, fault);
        return;
    }

    float duty;
    const float dt_seconds = (float)elapsed / (float)configTICK_RATE_HZ;
    if (pid->output_max < MOTOR_DUTY_LIMIT_PERMILLE)
    {
        const uint32_t startup_ms = now_ms - protection->started_ms;
        const uint32_t ramp_ms = startup_ms < MOTOR_SOFT_START_MS ? startup_ms : MOTOR_SOFT_START_MS;
        pid->output_max = (float)MOTOR_DUTY_LIMIT_PERMILLE * (float)ramp_ms / MOTOR_SOFT_START_MS;
    }
    if (!PID_Update(pid, status->target_cps, feedback_cps, dt_seconds, &duty))
    {
        StopMotor(status, pid, protection, MOTOR_FAULT_OUTPUT);
        return;
    }
    status->duty_permille = (int16_t)(lroundf(duty) * (int)status->direction);
    if (Motor_SetDuty(status->duty_permille) != HAL_OK)
    {
        StopMotor(status, pid, protection, MOTOR_FAULT_OUTPUT);
    }
}

static void StartMotorSpeedTask(void *argument)
{
    (void)argument;
    MotorControlStatus status = {.state = MOTOR_CONTROL_IDLE, .direction = MOTOR_DIRECTION_FORWARD};
    PID_Controller pid = { .kp = 0.0f };
    const uint32_t start_ms = HAL_GetTick();
    ProtectionState protection = {.last_motion_ms = start_ms, .last_drive_off_ms = start_ms};

    (void)BSP_Buzzer_Init();
    const bool encoder_ready = Motor_EncoderStart() == HAL_OK;
    if (!encoder_ready || Motor_Init() != HAL_OK ||
        !PID_Init(&pid, 0.12f, 0.80f, 0.0f, 0.0f, (float)MOTOR_DUTY_LIMIT_PERMILLE))
    {
        StopMotor(&status, &pid, &protection, MOTOR_FAULT_INITIALIZATION);
        UpdateAlarmOutputs(&status);
        PublishStatus(&status);
    }

    uint32_t previous_count = Motor_EncoderReadCount();
    TickType_t previous_tick = xTaskGetTickCount();
    TickType_t last_wake = previous_tick;

    for (;;)
    {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(MOTOR_SPEED_PERIOD_MS));
        const uint32_t count = Motor_EncoderReadCount();
        const TickType_t tick = xTaskGetTickCount();
        const TickType_t elapsed = tick - previous_tick;
        if (elapsed == 0U)
        {
            continue;
        }

        const int32_t delta = Motor_EncoderCalcDelta(previous_count, count);
        if (encoder_ready)
        {
            const float dt_seconds = (float)elapsed / (float)configTICK_RATE_HZ;
            const float raw_cps = (float)delta / dt_seconds;
            /* Match the 30 ms speed filter used when tuning this motor. */
            status.speed_cps += (raw_cps - status.speed_cps) * dt_seconds / (dt_seconds + 0.030f);
        }
        previous_count = count;
        previous_tick = tick;
        UpdateMotor(&status, &pid, &protection, delta, elapsed);
        const uint32_t now_ms = HAL_GetTick();
        status.restart_ready = status.state == MOTOR_CONTROL_IDLE && ReadyToStart(&status, &protection, now_ms);
        UpdateAlarmOutputs(&status);
        PublishStatus(&status);
        (void)HAL_IWDG_Refresh(&hiwdg);
    }
}

bool MotorSpeedTask_Create(void)
{
    return xTaskCreate(StartMotorSpeedTask, "MotorSpeed", MOTOR_SPEED_STACK_WORDS,
                       NULL, MOTOR_SPEED_PRIORITY, NULL) == pdPASS;
}

bool MotorSpeedTask_ReadStatus(MotorControlStatus *status)
{
    if (status == NULL)
    {
        return false;
    }
    taskENTER_CRITICAL();
    const bool available = status_available;
    if (available)
    {
        *status = motor_status;
    }
    taskEXIT_CRITICAL();
    return available;
}

bool MotorSpeedTask_ReadLatest(float *speed_cps)
{
    MotorControlStatus status;
    if (speed_cps == NULL || !MotorSpeedTask_ReadStatus(&status))
    {
        return false;
    }
    *speed_cps = status.speed_cps;
    return true;
}

static bool QueueTargetRequest(RequestType type, float target_cps, MotorDirection direction,
                               bool idle_only)
{
    if (!(target_cps >= MOTOR_TARGET_MIN_CPS && target_cps <= MOTOR_TARGET_MAX_CPS) ||
        (direction != MOTOR_DIRECTION_FORWARD && direction != MOTOR_DIRECTION_REVERSE))
    {
        return false;
    }
    taskENTER_CRITICAL();
    const bool running = motor_status.state == MOTOR_CONTROL_RUNNING;
    const bool can_start = type == REQUEST_RUN && motor_status.state == MOTOR_CONTROL_IDLE;
    const bool accepted = status_available && ((running && !idle_only) || can_start) &&
                          pending_request.type == REQUEST_NONE;
    if (accepted)
    {
        const RequestType queued_type = running ? REQUEST_SET_TARGET : type;
        pending_request = (MotorRequest){queued_type, target_cps, direction};
    }
    taskEXIT_CRITICAL();
    return accepted;
}

bool MotorSpeedTask_RequestRun(float target_cps)
{
    return QueueTargetRequest(REQUEST_RUN, target_cps, MOTOR_DIRECTION_FORWARD, false);
}

bool MotorSpeedTask_RequestLocalRun(float target_cps, MotorDirection direction)
{
    return QueueTargetRequest(REQUEST_RUN, target_cps, direction, true);
}

bool MotorSpeedTask_RequestSetTarget(float target_cps)
{
    return QueueTargetRequest(REQUEST_SET_TARGET, target_cps, MOTOR_DIRECTION_FORWARD, false);
}

void MotorSpeedTask_RequestStop(void)
{
    taskENTER_CRITICAL();
    pending_request.type = REQUEST_STOP;
    taskEXIT_CRITICAL();
}

bool MotorSpeedTask_RequestFaultReset(void)
{
    taskENTER_CRITICAL();
    const bool accepted = status_available && motor_status.state == MOTOR_CONTROL_FAULT &&
                          motor_status.fault != MOTOR_FAULT_INITIALIZATION &&
                          pending_request.type == REQUEST_NONE;
    if (accepted)
    {
        pending_request.type = REQUEST_RESET_FAULT;
    }
    taskEXIT_CRITICAL();
    return accepted;
}

void MotorSpeedTask_ToggleAlarmMute(void)
{
    taskENTER_CRITICAL();
    alarm_toggle_pending = !alarm_toggle_pending;
    taskEXIT_CRITICAL();
}
