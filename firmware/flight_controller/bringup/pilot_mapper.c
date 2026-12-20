#include "pilot_mapper.h"

#include <math.h>
#include <string.h>

static float clamp(float value, float minimum, float maximum)
{
    if (value < minimum) return minimum;
    if (value > maximum) return maximum;
    return value;
}

static float wrap_degrees(float value)
{
    float wrapped;
    if (!isfinite(value))
    {
        return 0.0f;
    }
    wrapped = fmodf(value + 180.0f, 360.0f);
    if (wrapped < 0.0f)
    {
        wrapped += 360.0f;
    }
    return wrapped - 180.0f;
}

static float remove_deadband(float value, float deadband)
{
    if (fabsf(value) <= deadband)
    {
        return 0.0f;
    }

    return copysignf(fabsf(value) - deadband, value);
}

void PILOT_MAPPER_Init(pilot_mapper_t *mapper)
{
    if (mapper == NULL)
    {
        return;
    }

    memset(mapper, 0, sizeof(*mapper));
    mapper->deadband_deg = 3.0f;
    mapper->sensitivity = 1.0f;
    mapper->max_angle_deg = 25.0f;
    mapper->filter_tau_s = 0.15f;
}

void PILOT_MAPPER_Configure(pilot_mapper_t *mapper, float deadbandDeg,
                       float sensitivity, float maxAngleDeg, float filterTauSeconds)
{
    if ((mapper == NULL) || !isfinite(deadbandDeg) || !isfinite(sensitivity) ||
        !isfinite(maxAngleDeg) || !isfinite(filterTauSeconds) ||
        (deadbandDeg < 0.0f) || (deadbandDeg > 15.0f) ||
        (sensitivity < 0.1f) || (sensitivity > 3.0f) ||
        (maxAngleDeg < 5.0f) || (maxAngleDeg > 60.0f) ||
        (filterTauSeconds < 0.05f) || (filterTauSeconds > 5.0f))
    {
        return;
    }

    mapper->deadband_deg = deadbandDeg;
    mapper->sensitivity = sensitivity;
    mapper->max_angle_deg = maxAngleDeg;
    mapper->filter_tau_s = filterTauSeconds;
}

void PILOT_MAPPER_Recenter(pilot_mapper_t *mapper, const attitude_t *attitude)
{
    if ((mapper == NULL) || (attitude == NULL))
    {
        return;
    }

    mapper->center_roll_deg = attitude->roll_deg;
    mapper->center_pitch_deg = attitude->pitch_deg;
    mapper->center_yaw_deg = attitude->yaw_deg;
    mapper->smoothed.roll_deg = 0.0f;
    mapper->smoothed.pitch_deg = 0.0f;
    mapper->smoothed.yaw_deg = 0.0f;
    mapper->initialized = true;
}

void PILOT_MAPPER_Update(pilot_mapper_t *mapper, const attitude_t *attitude,
                         float throttle, float dtSeconds, pilot_setpoint_t *setpoint)
{
    float desiredRoll;
    float desiredPitch;
    float desiredYaw;
    float alpha;

    if ((mapper == NULL) || (attitude == NULL) || (setpoint == NULL) ||
        !isfinite(throttle) || !isfinite(dtSeconds) ||
        (throttle < 0.0f) || (throttle > 1.0f) ||
        (dtSeconds <= 0.0f) || (dtSeconds > 1.0f))
    {
        return;
    }

    if (!mapper->initialized)
    {
        PILOT_MAPPER_Recenter(mapper, attitude);
    }

    desiredRoll = remove_deadband(wrap_degrees(attitude->roll_deg - mapper->center_roll_deg),
                                  mapper->deadband_deg) * mapper->sensitivity;
    desiredPitch = remove_deadband(wrap_degrees(attitude->pitch_deg - mapper->center_pitch_deg),
                                   mapper->deadband_deg) * mapper->sensitivity;
    desiredYaw = remove_deadband(wrap_degrees(attitude->yaw_deg - mapper->center_yaw_deg),
                                 mapper->deadband_deg) * mapper->sensitivity;

    desiredRoll = clamp(desiredRoll, -mapper->max_angle_deg, mapper->max_angle_deg);
    desiredPitch = clamp(desiredPitch, -mapper->max_angle_deg, mapper->max_angle_deg);
    desiredYaw = clamp(desiredYaw, -mapper->max_angle_deg, mapper->max_angle_deg);

    alpha = dtSeconds / (mapper->filter_tau_s + dtSeconds);
    mapper->smoothed.roll_deg += alpha * (desiredRoll - mapper->smoothed.roll_deg);
    mapper->smoothed.pitch_deg += alpha * (desiredPitch - mapper->smoothed.pitch_deg);
    mapper->smoothed.yaw_deg += alpha * (desiredYaw - mapper->smoothed.yaw_deg);
    mapper->smoothed.throttle = throttle;

    *setpoint = mapper->smoothed;
}
