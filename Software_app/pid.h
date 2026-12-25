#ifndef PID_H
#define PID_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    float kp;
    float ki;
    float kd;
    float output_min;
    float output_max;
    float integral;
    float previous_measurement;
    bool has_previous_measurement;
} PID_Controller;

/* Set kd to zero for PI control. Returns false for invalid settings.
 * Ykk bench gains: kp=0.12, ki=0.80, kd=0.0 at a nominal 10 ms period,
 * with speed in encoder counts/s and duty in permille. */
bool PID_Init(PID_Controller *pid, float kp, float ki, float kd,
              float output_min, float output_max);

/* Clear the integral and measurement history, retaining the configuration. */
void PID_Reset(PID_Controller *pid);

/* Call after PID_Init succeeds. dt_seconds is the actual sample interval.
 * Returns false on invalid input or computation, leaving state and output unchanged. */
bool PID_Update(PID_Controller *pid, float setpoint, float measurement,
                float dt_seconds, float *output);

#ifdef __cplusplus
}
#endif

#endif
