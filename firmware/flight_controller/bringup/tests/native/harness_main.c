#include "self_test.h"
#include "system_time.h"

#include <stdio.h>
#include <stdint.h>

static uint32_t s_cycles;

uint32_t SYSTEM_TIME_GetCycles(void)
{
    s_cycles++;
    return s_cycles;
}

uint32_t SYSTEM_TIME_CyclesFromMs(uint32_t milliseconds)
{
    return milliseconds * 1000U;
}

void SYSTEM_TIME_Init(void)
{
    s_cycles = 0U;
}

int main(void)
{
    if (!SELF_TEST_Run())
    {
        (void)fprintf(stderr, "Firmware self-test failed: %s\n",
                      SELF_TEST_GetFailureReason());
        return 1;
    }

    (void)puts("Firmware self-tests passed.");
    return 0;
}
