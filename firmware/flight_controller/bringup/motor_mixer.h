#ifndef MOTOR_MIXER_H
#define MOTOR_MIXER_H

#include <stdbool.h>

typedef struct
{
    float throttle;
    float roll;
    float pitch;
    float yaw;
} mixer_input_t;

typedef struct
{
    unsigned int m1;
    unsigned int m2;
    unsigned int m3;
    unsigned int m4;
} motor_outputs_t;

bool MOTOR_MixQuadX(const mixer_input_t *input, bool armed, motor_outputs_t *outputs);

#endif
