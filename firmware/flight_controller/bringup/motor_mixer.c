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
    float maximum;
    float minimum;
    float differentialSpan;
    float collective;
    float differentialScale;
    float shift;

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

    maximum = fmaxf(fmaxf(m1, m2), fmaxf(m3, m4));
    minimum = fminf(fminf(m1, m2), fminf(m3, m4));
    differentialSpan = maximum - minimum;
    if (differentialSpan > MOTOR_MAX)
    {
        collective = input->throttle * MOTOR_MAX;
        differentialScale = MOTOR_MAX / differentialSpan;
        m1 = collective + (m1 - collective) * differentialScale;
        m2 = collective + (m2 - collective) * differentialScale;
        m3 = collective + (m3 - collective) * differentialScale;
        m4 = collective + (m4 - collective) * differentialScale;
        maximum = fmaxf(fmaxf(m1, m2), fmaxf(m3, m4));
        minimum = fminf(fminf(m1, m2), fminf(m3, m4));
    }
    shift = (maximum > MOTOR_MAX) ? maximum - MOTOR_MAX :
            (minimum < 0.0f) ? minimum : 0.0f;
    m1 -= shift;
    m2 -= shift;
    m3 -= shift;
    m4 -= shift;

    outputs->m1 = quantize(m1);
    outputs->m2 = quantize(m2);
    outputs->m3 = quantize(m3);
    outputs->m4 = quantize(m4);
    return true;
}
