#include "fsl_common.h"
#include "fsl_port.h"
#include "fsl_gpio.h"
#include "fsl_clock.h"
#include "fsl_reset.h"

/*
 * Custom RGB LED pin initialization for FRDM-MCXA153
 *
 * Red   : P3_12
 * Green : P3_13
 * Blue  : P3_0
 *
 * All LEDs are active LOW.
 */

void BOARD_InitRGBPins(void)
{
    /* Enable GPIO and PORT clocks */
    CLOCK_EnableClock(kCLOCK_GateGPIO3);
    CLOCK_EnableClock(kCLOCK_GatePORT3);

    /* Release peripheral resets */
    RESET_ReleasePeripheralReset(kGPIO3_RST_SHIFT_RSTn);
    RESET_ReleasePeripheralReset(kPORT3_RST_SHIFT_RSTn);

    /* RGB LED pin numbers */
    const uint32_t pins[] = {12U, 13U, 0U};

    /* Configure all three pins */
    for (uint32_t i = 0; i < 3U; i++)
    {
        /* Select GPIO function */
        PORT_SetPinMux(PORT3, pins[i], kPORT_MuxAlt0);

        /* Configure as digital output, initially OFF */
        gpio_pin_config_t config = {
            .pinDirection = kGPIO_DigitalOutput,
            .outputLogic = 1U
        };

        GPIO_PinInit(GPIO3, pins[i], &config);
    }
}