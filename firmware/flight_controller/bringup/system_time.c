#include "system_time.h"
#include "fsl_common.h"

void SYSTEM_TIME_Init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

uint32_t SYSTEM_TIME_GetCycles(void)
{
    return DWT->CYCCNT;
}

uint32_t SYSTEM_TIME_CyclesFromMs(uint32_t milliseconds)
{
    return (SystemCoreClock / 1000U) * milliseconds;
}
