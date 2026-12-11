#ifndef FAILSAFE_H
#define FAILSAFE_H

#include <stdbool.h>
#include <stdint.h>

typedef enum
{
    FAILSAFE_OK = 0,
    FAILSAFE_SENSOR_STALE,
    FAILSAFE_INVALID_INPUT,
    FAILSAFE_EMERGENCY_STOP,
    FAILSAFE_NOT_ARMED
} failsafe_reason_t;

typedef struct
{
    bool armed;
    bool latched;
    failsafe_reason_t reason;
} failsafe_state_t;

void FAILSAFE_Init(failsafe_state_t *state);
void FAILSAFE_Disarm(failsafe_state_t *state, failsafe_reason_t reason, bool latch);
bool FAILSAFE_TryArm(failsafe_state_t *state, bool sensorCalibrated, bool sensorFresh);
bool FAILSAFE_IsArmed(const failsafe_state_t *state);

#endif
