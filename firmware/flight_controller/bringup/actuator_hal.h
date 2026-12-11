#ifndef ACTUATOR_HAL_H
#define ACTUATOR_HAL_H

#include "motor_mixer.h"

#include <stdbool.h>

#if defined(FC_MODE_HIL) == defined(FC_MODE_HARDWARE)
#error "Define exactly one of FC_MODE_HIL or FC_MODE_HARDWARE."
#endif

/* Hardware implementations must also require an independent physical interlock. */
bool ACTUATOR_HAL_Apply(const motor_outputs_t *requested, bool armed,
                        bool estop_latched, motor_outputs_t *effective);

#endif
