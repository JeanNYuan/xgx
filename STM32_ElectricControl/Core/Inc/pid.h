#ifndef PID_H
#define PID_H

#include <stdbool.h>

typedef struct
{
    float kp;
    float ki;
    float kd;
    float output_min;
    float output_max;
    float integral;         /* I contribution in output units. */
    float previous_error;
    bool has_previous;
} PIDController;

void PID_Reset(PIDController *pid);

/* dt_s is the time since the last sample. The first sample uses P only. */
float PID_Update(PIDController *pid, float error, float dt_s);

#endif
