#include "pid.h"

void PID_Reset(PIDController *pid)
{
    pid->integral = 0.0f;
    pid->previous_error = 0.0f;
    pid->has_previous = false;
}

float PID_Update(PIDController *pid, float error, float dt_s)
{
    float output = pid->kp * error + pid->integral;
    if (pid->has_previous && dt_s > 0.0f)
    {
        output += pid->kd * (error - pid->previous_error) / dt_s;

        const float step = pid->ki * error * dt_s;
        const float candidate = output + step;
        /* Allow the integral to unwind, but block growth past the output limits. */
        if ((step > 0.0f && candidate <= pid->output_max) ||
            (step < 0.0f && candidate >= pid->output_min))
        {
            pid->integral += step;
            output = candidate;
        }
    }
    pid->previous_error = error;
    pid->has_previous = true;

    if (output > pid->output_max)
    {
        return pid->output_max;
    }
    if (output < pid->output_min)
    {
        return pid->output_min;
    }
    return output;
}
