#include "actuator_hal.h"

#include <stddef.h>

#if !defined(FC_MODE_HIL)
#error "actuator_hal_hil.c is only available in FC_MODE_HIL."
#endif

bool ACTUATOR_HAL_Apply(const motor_outputs_t *requested, bool armed,
                        bool estop_latched, motor_outputs_t *effective)
{
    if ((requested == NULL) || (effective == NULL))
    {
        return false;
    }

    if (!armed || estop_latched)
    {
        effective->m1 = 0U;
        effective->m2 = 0U;
        effective->m3 = 0U;
        effective->m4 = 0U;
        return true;
    }

    if ((requested->m1 > 1000U) || (requested->m2 > 1000U) ||
        (requested->m3 > 1000U) || (requested->m4 > 1000U))
    {
        effective->m1 = 0U;
        effective->m2 = 0U;
        effective->m3 = 0U;
        effective->m4 = 0U;
        return false;
    }

    *effective = *requested;
    return true;
}
