#ifndef MOTOR_SPEED_TASK_H
#define MOTOR_SPEED_TASK_H

#include <stdbool.h>
#include <stdint.h>

enum
{
    MOTOR_TARGET_MIN_CPS = 600U,
    MOTOR_TARGET_MAX_CPS = 1200U
};

typedef enum
{
    MOTOR_DIRECTION_FORWARD = 1,
    MOTOR_DIRECTION_REVERSE = -1
} MotorDirection;

typedef enum
{
    MOTOR_CONTROL_IDLE = 0,
    MOTOR_CONTROL_RUNNING,
    MOTOR_CONTROL_FAULT
} MotorControlState;

typedef enum
{
    MOTOR_FAULT_NONE = 0,
    MOTOR_FAULT_INITIALIZATION,
    MOTOR_FAULT_POWER_SENSOR,
    MOTOR_FAULT_OVERCURRENT,
    MOTOR_FAULT_BUS_VOLTAGE,
    MOTOR_FAULT_ENCODER,
    MOTOR_FAULT_OVERSPEED,
    MOTOR_FAULT_TIMING,
    MOTOR_FAULT_OUTPUT,
    MOTOR_FAULT_TEMPERATURE_SENSOR,
    MOTOR_FAULT_VIBRATION_SENSOR,
    MOTOR_FAULT_MOTOR_OVERTEMP,
    MOTOR_FAULT_DRIVER_OVERTEMP,
    MOTOR_FAULT_OVERLOAD,
    MOTOR_FAULT_STALL,
    MOTOR_FAULT_VIBRATION
} MotorControlFault;

typedef struct
{
    MotorControlState state;
    MotorControlFault fault;
    float speed_cps;
    float target_cps;
    int16_t duty_permille;
    uint32_t sampled_ms; /* HAL tick when the motor task published this state. */
    bool overload_warning;
    bool restart_ready;
    bool alarm_muted;
    MotorDirection direction;
} MotorControlStatus;

/* Create the task after kernel initialization and before starting the scheduler. */
bool MotorSpeedTask_Create(void);

/* Copy the latest speed in encoder counts/s from task context. */
bool MotorSpeedTask_ReadLatest(float *speed_cps);

/* Commands are submitted from task context. True means the command was queued;
 * read the status to confirm that the control task accepted the transition. */
bool MotorSpeedTask_RequestRun(float target_cps);
/* An explicit local start from idle, in the selected direction. */
bool MotorSpeedTask_RequestLocalRun(float target_cps, MotorDirection direction);
/* Update the target of a running motor without starting a stopped motor. */
bool MotorSpeedTask_RequestSetTarget(float target_cps);
void MotorSpeedTask_RequestStop(void);
bool MotorSpeedTask_RequestFaultReset(void);
void MotorSpeedTask_ToggleAlarmMute(void);
bool MotorSpeedTask_ReadStatus(MotorControlStatus *status);

#endif
