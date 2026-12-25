#include "pid.h"

#include <math.h>
#include <stddef.h>

static float PID_Clamp(float value, float minimum, float maximum)
{
    if(value > maximum)return maximum;
    if(value < minimum)return minimum;
    return value;
}

bool PID_Init(PID_Controller *pid, float kp, float ki, float kd,
              float output_min, float output_max)
{
    if(pid == NULL || !isfinite(kp) || !isfinite(ki) || !isfinite(kd) ||
       !isfinite(output_min) || !isfinite(output_max) || output_min >= output_max)
    {
        return false;
    }

    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->output_min = output_min;
    pid->output_max = output_max;
    PID_Reset(pid);
    return true;
}

void PID_Reset(PID_Controller *pid)
{
    if(pid == NULL)return;

    pid->integral = 0.0f;
    pid->previous_measurement = 0.0f;
    pid->has_previous_measurement = false;
}

bool PID_Update(PID_Controller *pid, float setpoint, float measurement,
                float dt_seconds, float *output)
{
    if(pid == NULL || output == NULL || !isfinite(setpoint) || !isfinite(measurement) ||
       !isfinite(dt_seconds) || dt_seconds <= 0.0f)
    {
        return false;
    }

    float error = setpoint - measurement;
    float proportional = pid->kp * error;
    float derivative = 0.0f;
    if(pid->kd != 0.0f && pid->has_previous_measurement)
    {
        /* Differentiate the measurement to avoid a kick on setpoint changes. */
        derivative = -pid->kd * ((measurement - pid->previous_measurement) / dt_seconds);
    }

    float output_before_integration = proportional + derivative + pid->integral;
    float integral_step = pid->ki * error * dt_seconds;
    float proposed_output = output_before_integration + integral_step;
    if(!isfinite(proposed_output))return false;

    /* Limit integration toward saturation while allowing it to unwind. */
    if(proposed_output > pid->output_max && integral_step > 0.0f)
    {
        integral_step = output_before_integration < pid->output_max
                        ? pid->output_max - output_before_integration : 0.0f;
    }
    else if(proposed_output < pid->output_min && integral_step < 0.0f)
    {
        integral_step = output_before_integration > pid->output_min
                        ? pid->output_min - output_before_integration : 0.0f;
    }

    float integral = pid->integral + integral_step;
    if(!isfinite(integral))return false;

    pid->integral = integral;
    pid->previous_measurement = measurement;
    pid->has_previous_measurement = true;
    *output = PID_Clamp(output_before_integration + integral_step,
                        pid->output_min, pid->output_max);
    return true;
}
