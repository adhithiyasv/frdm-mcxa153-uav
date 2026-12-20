#include "pin_mux.h"
#include "fsl_clock.h"
#include "fsl_reset.h"
#include "board.h"
#include "app.h"
#include "system_time.h"
#include <stdint.h>

void BOARD_InitHardware(void)
{
    /* Initialize the 12 MHz FRO clock */
    BOARD_BootClockFRO12M();

    /* Select FRO12M as LPUART0 clock source */
    CLOCK_AttachClk(kFRO12M_to_LPUART0);

    /* Configure LPUART0 divider */
    CLOCK_SetClockDiv(kCLOCK_DivLPUART0, 1U);

    /* Enable LPUART0 clock gate */
    CLOCK_EnableClock(kCLOCK_GateLPUART0);

    /* Initialize board pins and peripherals */
    BOARD_InitBootPins();
    BOARD_InitRGBPins();

    SYSTEM_TIME_Init();
}