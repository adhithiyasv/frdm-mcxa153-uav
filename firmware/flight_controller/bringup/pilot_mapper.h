#ifndef PILOT_MAPPER_H
#define PILOT_MAPPER_H

#include "imu_processing.h"

#include <stdbool.h>

typedef struct
{
    float roll_deg;
    float pitch_deg;
    float yaw_deg;
    float throttle;
} pilot_setpoint_t;

typedef struct
{
    float deadband_deg;
    float sensitivity;
    float max_angle_deg;
    float filter_tau_s;
    float center_roll_deg;
    float center_pitch_deg;
    float center_yaw_deg;
    pilot_setpoint_t smoothed;
    bool initialized;
} pilot_mapper_t;

void PILOT_MAPPER_Init(pilot_mapper_t *mapper);
void PILOT_MAPPER_Configure(pilot_mapper_t *mapper, float deadbandDeg,
                       float sensitivity, float maxAngleDeg, float filterTauSeconds);
void PILOT_MAPPER_Recenter(pilot_mapper_t *mapper, const attitude_t *attitude);
void PILOT_MAPPER_Update(pilot_mapper_t *mapper, const attitude_t *attitude,
                         float throttle, float dtSeconds, pilot_setpoint_t *setpoint);

#endif
