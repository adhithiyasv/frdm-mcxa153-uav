#include "motor_mixer.h"

#include <math.h>

#define MOTOR_MAX 1000.0f
#define AXIS_AUTHORITY 250.0f

static float clamp(float value, float minimum, float maximum)
{
    if (value < minimum) return minimum;
    if (value > maximum) return maximum;
    return value;
}

static unsigned int quantize(float value)
{
    return (unsigned int)(clamp(value, 0.0f, MOTOR_MAX) + 0.5f);
}

bool MOTOR_MixQuadX(const mixer_input_t *input, bool armed, motor_outputs_t *outputs)
{
    float m1;
    float m2;
    float m3;
    float m4;

    if (outputs == NULL)
    {
        return false;
    }

    outputs->m1 = 0U;
    outputs->m2 = 0U;
    outputs->m3 = 0U;
    outputs->m4 = 0U;

    if (!armed)
    {
        return true;
    }

    if ((input == NULL) || !isfinite(input->throttle) || !isfinite(input->roll) ||
        !isfinite(input->pitch) || !isfinite(input->yaw) ||
        (input->throttle < 0.0f) || (input->throttle > 1.0f) ||
        (input->roll < -1.0f) || (input->roll > 1.0f) ||
        (input->pitch < -1.0f) || (input->pitch > 1.0f) ||
        (input->yaw < -1.0f) || (input->yaw > 1.0f))
    {
        return false;
    }

    m1 = (input->throttle * MOTOR_MAX) +
         (AXIS_AUTHORITY * input->roll) +
         (AXIS_AUTHORITY * input->pitch) +
         (AXIS_AUTHORITY * input->yaw);
    m2 = (input->throttle * MOTOR_MAX) -
         (AXIS_AUTHORITY * input->roll) +
         (AXIS_AUTHORITY * input->pitch) -
         (AXIS_AUTHORITY * input->yaw);
    m3 = (input->throttle * MOTOR_MAX) -
         (AXIS_AUTHORITY * input->roll) -
         (AXIS_AUTHORITY * input->pitch) +
         (AXIS_AUTHORITY * input->yaw);
    m4 = (input->throttle * MOTOR_MAX) +
         (AXIS_AUTHORITY * input->roll) -
         (AXIS_AUTHORITY * input->pitch) -
         (AXIS_AUTHORITY * input->yaw);

    outputs->m1 = quantize(m1);
    outputs->m2 = quantize(m2);
    outputs->m3 = quantize(m3);
    outputs->m4 = quantize(m4);
    return true;
}
