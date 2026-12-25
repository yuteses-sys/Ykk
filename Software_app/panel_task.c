#include "panel_task.h"

#include "FreeRTOS.h"
#include "task.h"

#include "bsp_encoder.h"
#include "bsp_keys.h"
#include "bsp_tft.h"
#include "motor_speed_task.h"
#include "sensor_task.h"
#include "storage_task.h"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

enum
{
    PANEL_TASK_STACK_WORDS = 512U,
    PANEL_TASK_PRIORITY = tskIDLE_PRIORITY,
    PANEL_CONTROL_STACK_WORDS = 256U,
    PANEL_KEY_POLL_MS = 2U,
    PANEL_SPEED_STEP_CPS = 10U,
    PANEL_START_WAIT_MS = 100U,
    PANEL_REFRESH_MS = 200U,
    PANEL_RETRY_MS = 1000U,
    PANEL_POWER_MAX_AGE_MS = 250U,
    PANEL_IMU_MAX_AGE_MS = 500U,
    PANEL_SLOW_MAX_AGE_MS = 2500U,
    PANEL_LEFT = 2U,
    PANEL_TOP = 3U,
    PANEL_ROW_HEIGHT = 16U,
    PANEL_ROWS = 8U,
    PANEL_LINE_CHARS = (TFT_WIDTH - PANEL_LEFT) / 6U
};

typedef struct
{
    char lines[PANEL_ROWS][PANEL_LINE_CHARS + 1U];
} PanelFrame;

typedef enum
{
    PANEL_PAGE_MOTOR,
    PANEL_PAGE_SENSORS,
    PANEL_PAGE_POWER_STATS,
    PANEL_PAGE_FAULTS,
    PANEL_PAGE_COUNT
} PanelPage;

typedef enum
{
    CLOCK_EDIT_NONE,
    CLOCK_EDIT_YEAR,
    CLOCK_EDIT_MONTH,
    CLOCK_EDIT_DAY,
    CLOCK_EDIT_HOUR,
    CLOCK_EDIT_MINUTE
} ClockField;

typedef struct
{
    StorageSettings selected;
    PanelPage page;
    uint8_t fault_index;
    ClockField clock_field;
    DS3231M_DateTime clock;
} PanelControl;

static PanelControl controls = {.selected = {.target_cps = MOTOR_TARGET_MIN_CPS}};

static void SetLine(PanelFrame *frame, unsigned row, const char *format, ...)
{
    char *line = frame->lines[row];
    va_list args;
    va_start(args, format);
    const int length = vsnprintf(line, sizeof(frame->lines[row]), format, args);
    va_end(args);
    size_t used = length < 0 ? 0U : (size_t)length;
    if (used > PANEL_LINE_CHARS)
    {
        used = PANEL_LINE_CHARS;
    }
    memset(line + used, ' ', PANEL_LINE_CHARS - used);
    line[PANEL_LINE_CHARS] = '\0';
}

static const char *ReadingProblem(bool ready, const SensorReadingStatus *reading,
                                  uint32_t now_ms, uint32_t max_age_ms)
{
    if (!ready)
    {
        return "WAIT";
    }
    if (!reading->valid)
    {
        return reading->status == HAL_BUSY && reading->sampled_ms == 0U ? "WAIT" : "ERR";
    }
    return now_ms - reading->sampled_ms > max_age_ms ? "STALE" : NULL;
}

static void SetReading(PanelFrame *frame, unsigned row, const char *label, float value,
                       unsigned decimals, const char *unit, const char *problem)
{
    if (problem != NULL)
    {
        SetLine(frame, row, "%s %s", label, problem);
        return;
    }

    unsigned long scale = 1U;
    for (unsigned index = 0; index < decimals; ++index)
    {
        scale *= 10U;
    }
    const float scaled = fabsf(value) * (float)scale + 0.5f;
    if (!(scaled < 1000000000.0f))
    {
        SetLine(frame, row, "%s RANGE", label);
        return;
    }
    const unsigned long magnitude = (unsigned long)scaled;
    const char *sign = value < 0.0f && magnitude != 0U ? "-" : "";
    if (decimals == 0U)
    {
        SetLine(frame, row, "%s %s%lu %s", label, sign, magnitude, unit);
    }
    else
    {
        SetLine(frame, row, "%s %s%lu.%0*lu %s", label, sign, magnitude / scale,
                (int)decimals, magnitude % scale, unit);
    }
}

static void DrawMotorPage(PanelFrame *frame, const SensorSnapshot *data, bool ready,
                          uint32_t now_ms, const StorageSettings *selected, const StorageStatus *storage)
{
    float speed = 0.0f;
    const bool speed_ready = MotorSpeedTask_ReadLatest(&speed);

    const bool saved = storage->settings_valid && storage->settings.target_cps == selected->target_cps &&
                       storage->settings.reverse == selected->reverse;
    SetLine(frame, 0U, "1/4 %u %s %s", (unsigned)selected->target_cps,
            selected->reverse != 0U ? "REV" : "FWD",
            saved ? "SAVED" : (storage->available ? "EDIT" : "FLASH?"));
    SetReading(frame, 1U, "SPD", speed, 0U, "CNT/S", speed_ready ? NULL : "WAIT");
    SetReading(frame, 2U, "BUS", data->bus_voltage_v, 2U, "V",
               ReadingProblem(ready, &data->bus_voltage_status, now_ms, PANEL_POWER_MAX_AGE_MS));
    SetReading(frame, 3U, "I", data->current_a * 1000.0f, 0U, "MA",
               ReadingProblem(ready, &data->current_status, now_ms, PANEL_POWER_MAX_AGE_MS));
    SetReading(frame, 4U, "MOTOR", data->motor_temperature_c, 1U, "C",
               ReadingProblem(ready, &data->motor_temperature_status, now_ms, PANEL_SLOW_MAX_AGE_MS));
    SetReading(frame, 5U, "DRIVER", data->driver_temperature_c, 1U, "C",
               ReadingProblem(ready, &data->driver_temperature_status, now_ms, PANEL_SLOW_MAX_AGE_MS));
    SetReading(frame, 6U, "POWER", data->power_w, 2U, "W",
               ReadingProblem(ready, &data->power_status, now_ms, PANEL_POWER_MAX_AGE_MS));
}

static void DrawSensorPage(PanelFrame *frame, const SensorSnapshot *data, bool ready,
                           uint32_t now_ms)
{
    SetLine(frame, 0U, "2/4 CLOCK / IMU");
    const char *clock_problem = ReadingProblem(ready, &data->clock_status, now_ms,
                                               PANEL_SLOW_MAX_AGE_MS);
    if (clock_problem == NULL)
    {
        SetLine(frame, 1U, "DATE %04u-%02u-%02u", (unsigned)data->clock.year,
                (unsigned)data->clock.month, (unsigned)data->clock.day);
        if (data->clock.oscillator_stopped)
        {
            SetLine(frame, 2U, "RTC UNVERIFIED");
        }
        else
        {
            SetLine(frame, 2U, "TIME %02u:%02u:%02u", (unsigned)data->clock.hours,
                    (unsigned)data->clock.minutes, (unsigned)data->clock.seconds);
        }
    }
    else
    {
        SetLine(frame, 1U, "CLOCK %s", clock_problem);
        SetLine(frame, 2U, "%s", "");
    }

    const char *imu_problem = ReadingProblem(ready, &data->imu_status, now_ms,
                                             PANEL_IMU_MAX_AGE_MS);
    if (imu_problem == NULL)
    {
        SetLine(frame, 3U, "ACC %d %d %d", (int)data->imu.accel_x,
                (int)data->imu.accel_y, (int)data->imu.accel_z);
        SetLine(frame, 4U, "GYR %d %d %d", (int)data->imu.gyro_x,
                (int)data->imu.gyro_y, (int)data->imu.gyro_z);
    }
    else
    {
        SetLine(frame, 3U, "IMU %s", imu_problem);
        SetLine(frame, 4U, "%s", "");
    }
    const char *vibration_problem = ReadingProblem(ready, &data->vibration_status,
                                                   now_ms, PANEL_IMU_MAX_AGE_MS);
    SetReading(frame, 5U, "VIB RMS", data->vibration_rms_g, 3U, "G", vibration_problem);
    SetReading(frame, 6U, "VIB PEAK", data->vibration_peak_g, 3U, "G", vibration_problem);
}

static void DrawPowerStatsPage(PanelFrame *frame, const SensorSnapshot *data, bool ready,
                               uint32_t now_ms)
{
    const char *voltage_problem = ReadingProblem(ready, &data->bus_voltage_status,
                                                 now_ms, PANEL_POWER_MAX_AGE_MS);
    const char *current_problem = ReadingProblem(ready, &data->current_status,
                                                 now_ms, PANEL_POWER_MAX_AGE_MS);
    const char *power_problem = ReadingProblem(ready, &data->power_status,
                                               now_ms, PANEL_POWER_MAX_AGE_MS);
    SetLine(frame, 0U, "3/4 POWER STATS");
    SetReading(frame, 1U, "V AVG", data->voltage_average_v, 2U, "V", voltage_problem);
    SetReading(frame, 2U, "V PEAK", data->voltage_peak_v, 2U, "V", voltage_problem);
    SetReading(frame, 3U, "I AVG", data->current_average_a * 1000.0f, 0U, "MA", current_problem);
    SetReading(frame, 4U, "I PEAK", data->current_peak_a * 1000.0f, 0U, "MA", current_problem);
    SetReading(frame, 5U, "P AVG", data->power_average_w, 2U, "W", power_problem);
    SetReading(frame, 6U, "P PEAK", data->power_peak_w, 2U, "W", power_problem);
}

static void DrawFaultPage(PanelFrame *frame, uint8_t index, const StorageStatus *storage)
{
    StorageFault fault;
    if (!StorageTask_ReadFault(index, &fault))
    {
        SetLine(frame, 0U, "4/4 FAULT LOG");
        SetLine(frame, 1U, storage->available ? "EMPTY" : "FLASH WAIT/ERR");
        for (unsigned row = 2U; row < 7U; ++row) SetLine(frame, row, "%s", "");
        return;
    }

    SetLine(frame, 0U, "4/4 LOG %u/%u", (unsigned)index + 1U, (unsigned)storage->fault_count);
    SetLine(frame, 1U, "CODE %u SPD %d", (unsigned)fault.fault, (int)fault.speed_cps);
    if ((fault.valid & STORAGE_HAS_CLOCK) != 0U)
    {
        SetLine(frame, 2U, "DATE %04u-%02u-%02u", (unsigned)fault.time.year,
                (unsigned)fault.time.month, (unsigned)fault.time.day);
        SetLine(frame, 3U, "TIME %02u:%02u:%02u", (unsigned)fault.time.hours,
                (unsigned)fault.time.minutes, (unsigned)fault.time.seconds);
    }
    else
    {
        SetLine(frame, 2U, "RTC INVALID");
        SetLine(frame, 3U, "UPTIME %lu S", (unsigned long)(fault.uptime_ms / 1000U));
    }
    SetLine(frame, 4U, "SET %u DUTY %d", (unsigned)fault.target_cps, (int)fault.duty_permille);
    SetReading(frame, 5U, "BUS", fault.voltage_mv / 1000.0f, 2U, "V",
               (fault.valid & STORAGE_HAS_VOLTAGE) != 0U ? NULL : "N/A");
    SetReading(frame, 6U, "CURRENT", (float)fault.current_ma, 0U, "MA",
               (fault.valid & STORAGE_HAS_CURRENT) != 0U ? NULL : "N/A");
}

static void DrawClockSetup(PanelFrame *frame, const PanelControl *control)
{
    static const char *const labels[] = {"", "YEAR", "MONTH", "DAY", "HOUR", "MINUTE"};
    SetLine(frame, 0U, "SET CLOCK %s", labels[control->clock_field]);
    SetLine(frame, 1U, "%04u-%02u-%02u", (unsigned)control->clock.year,
            (unsigned)control->clock.month, (unsigned)control->clock.day);
    SetLine(frame, 2U, "%02u:%02u:00", (unsigned)control->clock.hours,
            (unsigned)control->clock.minutes);
    SetLine(frame, 3U, "TURN: CHANGE VALUE");
    SetLine(frame, 4U, control->clock_field == CLOCK_EDIT_MINUTE ? "PRESS: SET CLOCK" : "PRESS: NEXT FIELD");
    for (unsigned row = 5U; row < 8U; ++row) SetLine(frame, row, "%s", "");
}

static bool RefreshPanel(PanelFrame *last)
{
    PanelFrame frame;
    SensorSnapshot data = {.bus_voltage_v = 0.0f};
    const bool ready = SensorTask_ReadLatest(&data);
    const uint32_t now_ms = HAL_GetTick();
    taskENTER_CRITICAL();
    const PanelControl control = controls;
    taskEXIT_CRITICAL();
    StorageStatus storage;
    StorageTask_ReadStatus(&storage);
    switch (control.page)
    {
    case PANEL_PAGE_SENSORS:
        if (control.clock_field == CLOCK_EDIT_NONE) DrawSensorPage(&frame, &data, ready, now_ms);
        else DrawClockSetup(&frame, &control);
        break;
    case PANEL_PAGE_POWER_STATS:
        DrawPowerStatsPage(&frame, &data, ready, now_ms);
        break;
    case PANEL_PAGE_FAULTS:
        DrawFaultPage(&frame, control.fault_index, &storage);
        break;
    default:
        DrawMotorPage(&frame, &data, ready, now_ms, &control.selected, &storage);
        break;
    }
    MotorControlStatus motor;
    const bool motor_ready = MotorSpeedTask_ReadStatus(&motor);
    if (control.clock_field != CLOCK_EDIT_NONE)
    {
        SetLine(&frame, 7U, "KEY1 OR KEY2 CANCEL");
    }
    else if (control.page == PANEL_PAGE_FAULTS)
    {
        SetLine(&frame, 7U, storage.fault_lost ? "LOG OVERRUN" : "KNOB LOG / KEY1");
    }
    else if (motor_ready && motor.state == MOTOR_CONTROL_FAULT)
    {
        SetLine(&frame, 7U, "FAULT %u %s / FUNC RST", (unsigned)motor.fault,
                motor.alarm_muted ? "MUTE" : "BEEP");
    }
    else if (motor_ready && motor.overload_warning)
    {
        SetLine(&frame, 7U, "OVERLOAD WARN / KEY1");
    }
    else if (control.page == PANEL_PAGE_MOTOR)
    {
        SetLine(&frame, 7U, motor_ready && motor.alarm_muted ? "K2 RUN/STOP BUZZ OFF" :
                                                              "K2 RUN/STOP FUNC DIR");
    }
    else if (control.page == PANEL_PAGE_SENSORS)
    {
        SetLine(&frame, 7U, "PRESS CLOCK / KEY1");
    }
    else
    {
        SetLine(&frame, 7U, "KEY 1: NEXT PAGE");
    }

    for (unsigned row = 0U; row < PANEL_ROWS; ++row)
    {
        if (memcmp(frame.lines[row], last->lines[row], sizeof(frame.lines[row])) == 0)
        {
            continue;
        }
        const uint16_t y = (uint16_t)(PANEL_TOP + row * PANEL_ROW_HEIGHT);
        const uint16_t color = row == 0U ? TFT_GREEN : TFT_WHITE;
        if (BSP_TFT_DrawText(PANEL_LEFT, y, frame.lines[row], color, TFT_BLACK, 1U) != HAL_OK)
        {
            return false;
        }
        memcpy(last->lines[row], frame.lines[row], sizeof(frame.lines[row]));
    }
    return true;
}

static uint16_t WrapClockValue(uint16_t value, int step, uint16_t minimum, uint16_t maximum)
{
    const int next = (int)value + step;
    if (next > maximum) return minimum;
    if (next < minimum) return maximum;
    return (uint16_t)next;
}

static void AdjustClock(PanelControl *control, int step)
{
    DS3231M_DateTime *time = &control->clock;
    switch (control->clock_field)
    {
    case CLOCK_EDIT_YEAR:
        time->year = WrapClockValue(time->year, step, 2000U, 2099U);
        break;
    case CLOCK_EDIT_MONTH:
        time->month = (uint8_t)WrapClockValue(time->month, step, 1U, 12U);
        break;
    case CLOCK_EDIT_DAY:
        time->day = (uint8_t)WrapClockValue(time->day, step, 1U, DS3231M_DaysInMonth(time->year, time->month));
        break;
    case CLOCK_EDIT_HOUR:
        time->hours = (uint8_t)WrapClockValue(time->hours, step, 0U, 23U);
        break;
    case CLOCK_EDIT_MINUTE:
        time->minutes = (uint8_t)WrapClockValue(time->minutes, step, 0U, 59U);
        break;
    default:
        break;
    }
    const uint8_t last_day = DS3231M_DaysInMonth(time->year, time->month);
    if (time->day > last_day) time->day = last_day;
}

static bool PollClockSetup(PanelControl *control, bool idle, uint8_t keys, int step)
{
    if (control->clock_field == CLOCK_EDIT_NONE)
    {
        if (control->page != PANEL_PAGE_SENSORS || !idle || keys != BSP_KEY_ENCODER) return false;

        SensorSnapshot data;
        control->clock = (DS3231M_DateTime){
            .year = 2026U, .month = 12U, .day = 12U, .hours = 15U, .minutes = 52U};
        if (SensorTask_ReadLatest(&data) && data.clock_status.valid && !data.clock.oscillator_stopped &&
            data.clock.year >= 2000U && data.clock.year <= 2099U) control->clock = data.clock;
        control->clock.seconds = 0U;
        control->clock_field = CLOCK_EDIT_YEAR;
        return true;
    }

    if ((keys & BSP_KEY_2) != 0U) MotorSpeedTask_RequestStop();
    if (!idle || (keys & (BSP_KEY_1 | BSP_KEY_2)) != 0U)
    {
        control->clock_field = CLOCK_EDIT_NONE;
        return true;
    }
    if (step != 0) AdjustClock(control, step);
    if ((keys & BSP_KEY_ENCODER) != 0U)
    {
        if (control->clock_field == CLOCK_EDIT_MINUTE)
        {
            if (SensorTask_RequestSetClock(&control->clock)) control->clock_field = CLOCK_EDIT_NONE;
        }
        else
        {
            control->clock_field = (ClockField)(control->clock_field + 1U);
        }
    }
    return true;
}

static void StartPanelControls(void *argument)
{
    (void)argument;
    BSP_Keys_Init();
    BSP_Encoder_Init();
    PanelControl control = controls;
    bool settings_resolved = false;
    bool start_pending = false;
    uint32_t requested_ms = 0U;

    for (;;)
    {
        const uint32_t now = HAL_GetTick();
        uint8_t keys = BSP_Keys_Poll();
        if ((keys & BSP_KEY_ENCODER_HOLD) != 0U)
        {
            MotorSpeedTask_ToggleAlarmMute();
            keys &= (uint8_t)~BSP_KEY_ENCODER_HOLD;
        }
        int step = BSP_Encoder_Poll();
        MotorControlStatus motor;
        const bool motor_ready = MotorSpeedTask_ReadStatus(&motor);
        const bool running = motor_ready && motor.state == MOTOR_CONTROL_RUNNING;
        if (running || now - requested_ms >= PANEL_START_WAIT_MS) start_pending = false;
        if (PollClockSetup(&control, motor_ready && motor.state == MOTOR_CONTROL_IDLE && !start_pending,
                           keys, step))
        {
            keys = 0U;
            step = 0;
        }

        if (!settings_resolved)
        {
            StorageStatus storage;
            StorageTask_ReadStatus(&storage);
            if (storage.settings_valid) control.selected = storage.settings;
            settings_resolved = storage.available || step != 0 ||
                                (keys & (BSP_KEY_2 | BSP_KEY_FUNC | BSP_KEY_ENCODER)) != 0U;
        }

        if ((keys & BSP_KEY_1) != 0U)
        {
            control.page = (PanelPage)((control.page + 1U) % PANEL_PAGE_COUNT);
            control.fault_index = 0U;
        }
        if (step != 0 && control.page == PANEL_PAGE_FAULTS)
        {
            StorageStatus storage;
            StorageTask_ReadStatus(&storage);
            const int index = (int)control.fault_index + step;
            if (index >= 0 && index < storage.fault_count) control.fault_index = (uint8_t)index;
        }
        else if (step != 0)
        {
            const int target = (int)control.selected.target_cps + step * (int)PANEL_SPEED_STEP_CPS;
            control.selected.target_cps = (uint16_t)(target < (int)MOTOR_TARGET_MIN_CPS ? MOTOR_TARGET_MIN_CPS :
                                          target > (int)MOTOR_TARGET_MAX_CPS ? MOTOR_TARGET_MAX_CPS : (unsigned)target);
        }

        if ((keys & BSP_KEY_FUNC) != 0U)
        {
            if (motor_ready && motor.state == MOTOR_CONTROL_FAULT)
            {
                (void)MotorSpeedTask_RequestFaultReset();
            }
            else
            {
                MotorSpeedTask_RequestStop();
                start_pending = false;
                control.selected.reverse = running ? (uint8_t)(motor.direction == MOTOR_DIRECTION_FORWARD) :
                                                     (uint8_t)(control.selected.reverse ^ 1U);
            }
        }
        else if ((keys & BSP_KEY_2) != 0U)
        {
            if (running || start_pending)
            {
                MotorSpeedTask_RequestStop();
                start_pending = false;
            }
            else if (motor_ready && motor.restart_ready)
            {
                const MotorDirection direction = control.selected.reverse != 0U ? MOTOR_DIRECTION_REVERSE :
                                                                                 MOTOR_DIRECTION_FORWARD;
                start_pending = MotorSpeedTask_RequestLocalRun(control.selected.target_cps, direction);
                requested_ms = now;
            }
        }
        else if ((keys & BSP_KEY_ENCODER) != 0U && control.page != PANEL_PAGE_FAULTS)
        {
            (void)StorageTask_SaveSettings(&control.selected);
            if (running)
            {
                (void)MotorSpeedTask_RequestSetTarget(control.selected.target_cps);
            }
        }

        taskENTER_CRITICAL();
        controls = control;
        taskEXIT_CRITICAL();
        vTaskDelay(pdMS_TO_TICKS(PANEL_KEY_POLL_MS));
    }
}

static void StartPanelTask(void *argument)
{
    (void)argument;

    bool display_ready = false;
    bool redraw = true;
    uint32_t last_init_ms = HAL_GetTick() - PANEL_RETRY_MS;
    uint32_t last_refresh_ms = 0U;
    PanelFrame last = {.lines = {{0}}};

    for (;;)
    {
        const uint32_t now_ms = HAL_GetTick();
        if (!display_ready && now_ms - last_init_ms >= PANEL_RETRY_MS)
        {
            display_ready = BSP_TFT_Init() == HAL_OK &&
                            BSP_TFT_FillScreen(TFT_BLACK) == HAL_OK;
            last_init_ms = HAL_GetTick();
            if (display_ready)
            {
                memset(&last, 0, sizeof(last));
                redraw = true;
            }
        }
        if (display_ready && (redraw || now_ms - last_refresh_ms >= PANEL_REFRESH_MS))
        {
            display_ready = RefreshPanel(&last);
            last_refresh_ms = HAL_GetTick();
            redraw = false;
            if (!display_ready)
            {
                last_init_ms = last_refresh_ms;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(10U));
    }
}

bool PanelTask_Create(void)
{
    return xTaskCreate(StartPanelControls, "PanelKeys", PANEL_CONTROL_STACK_WORDS,
                       NULL, tskIDLE_PRIORITY + 1U, NULL) == pdPASS &&
           xTaskCreate(StartPanelTask, "Panel", PANEL_TASK_STACK_WORDS,
                       NULL, PANEL_TASK_PRIORITY, NULL) == pdPASS;
}
