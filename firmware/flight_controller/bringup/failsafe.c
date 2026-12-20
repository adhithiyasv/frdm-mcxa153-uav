#include "failsafe.h"

#include <stddef.h>

void FAILSAFE_Init(failsafe_state_t *state)
{
    if (state != NULL)
    {
        state->armed = false;
        state->latched = false;
        state->reason = FAILSAFE_NOT_ARMED;
    }
}

void FAILSAFE_Disarm(failsafe_state_t *state, failsafe_reason_t reason, bool latch)
{
    if (state != NULL)
    {
        state->armed = false;
        state->latched = state->latched || latch;
        if (!state->latched || latch)
        {
            state->reason = reason;
        }
    }
}

bool FAILSAFE_TryArm(failsafe_state_t *state, bool sensorCalibrated, bool sensorFresh)
{
    if ((state == NULL) || state->latched || !sensorCalibrated || !sensorFresh)
    {
        return false;
    }

    state->armed = true;
    state->reason = FAILSAFE_OK;
    return true;
}

bool FAILSAFE_IsArmed(const failsafe_state_t *state)
{
    return (state != NULL) && state->armed && !state->latched;
}
