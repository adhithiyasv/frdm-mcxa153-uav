#include "pin_mux.h"
#include "peripherals.h"
#include "fsl_clock.h"
#include "fsl_reset.h"
#include "fsl_gpio.h"
#include "board.h"
#include "app.h"
#include "system_time.h"
#include <stdint.h>

volatile uint32_t diag_sel_after_attach = 0;
volatile uint32_t diag_div_after_set = 0;
volatile uint32_t diag_sel_after_pins = 0;
volatile uint32_t diag_div_after_pins = 0;

void BOARD_InitHardware(void)
{
    /* Initialize the 12 MHz FRO clock */
    BOARD_BootClockFRO12M();

    /* Select FRO12M as LPUART0 clock source */
    CLOCK_AttachClk(kFRO12M_to_LPUART0);

    diag_sel_after_attach = MRCC0->MRCC_LPUART0_CLKSEL;

    /* Configure LPUART0 divider */
    CLOCK_SetClockDiv(kCLOCK_DivLPUART0, 1U);

    diag_div_after_set = MRCC0->MRCC_LPUART0_CLKDIV;

    /* Enable LPUART0 clock gate */
    CLOCK_EnableClock(kCLOCK_GateLPUART0);

    /* Initialize board pins and peripherals */
    BOARD_InitBootPins();

    diag_sel_after_pins = MRCC0->MRCC_LPUART0_CLKSEL;
    diag_div_after_pins = MRCC0->MRCC_LPUART0_CLKDIV;

    /* Configure RGB LED GPIO pins */
    gpio_pin_config_t config = {
        .pinDirection = kGPIO_DigitalOutput,
        .outputLogic = 1U
    };

    GPIO_PinInit(GPIO3, 12U, &config);
    GPIO_PinInit(GPIO3, 13U, &config);
    GPIO_PinInit(GPIO3, 0U, &config);

    /* Turn all RGB LEDs OFF */
    GPIO_PortSet(GPIO3,
        (1UL << 12U) |
        (1UL << 13U) |
        (1UL << 0U));

    SYSTEM_TIME_Init();
}