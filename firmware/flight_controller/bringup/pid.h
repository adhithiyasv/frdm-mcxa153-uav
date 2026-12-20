#ifndef PID_H
#define PID_H

#include <stdbool.h>

typedef struct
{
    float kp;
    float ki;
    float kd;
    float integral;
    float previousError;
    float previousMeasurement;
    float outputMinimum;
    float outputMaximum;
    bool initialized;
} pid_controller_t;

void PID_Init(pid_controller_t *pid, float kp, float ki, float kd,
              float outputMinimum, float outputMaximum);
float PID_Update(pid_controller_t *pid, float setpoint, float measurement, float dtSeconds);
void PID_Reset(pid_controller_t *pid);

#endif
