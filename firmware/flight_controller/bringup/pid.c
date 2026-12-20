#include "pid.h"

#include <math.h>
#include <string.h>

static float clamp(float value, float minimum, float maximum)
{
    if (value < minimum) return minimum;
    if (value > maximum) return maximum;
    return value;
}

void PID_Init(pid_controller_t *pid, float kp, float ki, float kd,
              float outputMinimum, float outputMaximum)
{
    if (pid == NULL)
    {
        return;
    }

    memset(pid, 0, sizeof(*pid));
    if (!isfinite(kp) || !isfinite(ki) || !isfinite(kd) ||
        !isfinite(outputMinimum) || !isfinite(outputMaximum) ||
        (outputMinimum >= outputMaximum))
    {
        return;
    }

    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->outputMinimum = outputMinimum;
    pid->outputMaximum = outputMaximum;
}

float PID_Update(pid_controller_t *pid, float setpoint, float measurement, float dtSeconds)
{
    float error;
    float derivative;
    float candidateIntegral;
    float integralMinimum;
    float integralMaximum;
    float rawOutput;
    float output;

    if ((pid == NULL) || !isfinite(setpoint) || !isfinite(measurement) ||
        !isfinite(dtSeconds) || (dtSeconds <= 0.0f) || (dtSeconds > 1.0f) ||
        (pid->outputMinimum >= pid->outputMaximum))
    {
        return 0.0f;
    }

    error = setpoint - measurement;
    if (!isfinite(error))
    {
        return 0.0f;
    }
    derivative = pid->initialized ?
        -(measurement - pid->previousMeasurement) / dtSeconds : 0.0f;
    candidateIntegral = pid->integral;
    if (pid->ki != 0.0f)
    {
        candidateIntegral += error * dtSeconds;
        if (pid->ki > 0.0f)
        {
            integralMinimum = pid->outputMinimum / pid->ki;
            integralMaximum = pid->outputMaximum / pid->ki;
        }
        else
        {
            integralMinimum = pid->outputMaximum / pid->ki;
            integralMaximum = pid->outputMinimum / pid->ki;
        }
        candidateIntegral = clamp(candidateIntegral, integralMinimum,
                                  integralMaximum);
    }
    rawOutput = (pid->kp * error) + (pid->ki * candidateIntegral) + (pid->kd * derivative);
    output = clamp(rawOutput, pid->outputMinimum, pid->outputMaximum);

    if ((rawOutput == output) ||
        ((rawOutput > output) && (error < 0.0f)) ||
        ((rawOutput < output) && (error > 0.0f)))
    {
        if (pid->ki != 0.0f)
        {
            pid->integral = candidateIntegral;
        }
    }

    pid->previousError = error;
    pid->previousMeasurement = measurement;
    pid->initialized = true;
    return output;
}

void PID_Reset(pid_controller_t *pid)
{
    if (pid != NULL)
    {
        pid->integral = 0.0f;
        pid->previousError = 0.0f;
        pid->previousMeasurement = 0.0f;
        pid->initialized = false;
    }
}
