#include "led_pwm_sim.h"

#include "board.h"
#include "fsl_clock.h"
#include "fsl_gpio.h"
#include "fsl_port.h"
#include "fsl_pwm.h"
#include "fsl_reset.h"

#include <stddef.h>
#include <stdint.h>

#if !defined(FC_MODE_HIL)
#error "RGB motor visualization is only available in FC_MODE_HIL."
#endif

#define LED_PWM_FREQUENCY_HZ 1000U
#define LED_PWM_BLUE_PIN BOARD_LED_BLUE_GPIO_PIN
#define LED_PWM_GREEN_PIN BOARD_LED_GREEN_GPIO_PIN
#define LED_PWM_RED_PIN BOARD_LED_RED_GPIO_PIN
#define LED_PWM_BLUE_MASK (1UL << LED_PWM_BLUE_PIN)
#define LED_PWM_GREEN_MASK (1UL << LED_PWM_GREEN_PIN)
#define LED_PWM_RED_MASK (1UL << LED_PWM_RED_PIN)
#define LED_PWM_RGB_MASK (LED_PWM_BLUE_MASK | LED_PWM_GREEN_MASK | LED_PWM_RED_MASK)
#define LED_PWM_MOTOR_MAX 1000U
#define LED_PWM_DIFFERENTIAL_FULL_SCALE 1000U
#define LED_PWM_MIN_ARMED_BRIGHTNESS 20U

static bool s_initialized;
static bool s_motorPwmActive;
static uint8_t s_bluePercent;
static uint8_t s_greenPercent;
static uint32_t s_statusPins;

static uint8_t scale_motor_percent(uint32_t value, uint32_t scale)
{
    uint32_t scaled = (value * scale + LED_PWM_MOTOR_MAX / 2U) /
                      LED_PWM_MOTOR_MAX;
    return (uint8_t)((scaled > 100U) ? 100U : scaled);
}

static void set_gpio_leds(uint32_t activeLowPins)
{
    GPIO_PortSet(GPIO3, LED_PWM_RGB_MASK);
    GPIO_PortClear(GPIO3, activeLowPins);
    s_statusPins = activeLowPins;
}

static void set_motor_pwm(uint8_t bluePercent, uint8_t greenPercent)
{
    uint16_t maxVal = FLEXPWM0->SM[kPWM_Module_1].VAL1;
    uint32_t greenPeriod = (uint32_t)maxVal + 1U;
    uint32_t rawPulse = (greenPeriod * greenPercent) / 100U;
    uint16_t greenPulse = (rawPulse > maxVal) ? maxVal : (uint16_t)rawPulse;

    PWM_UpdatePwmDutycycle(FLEXPWM0, kPWM_Module_0, kPWM_PwmA,
                           kPWM_EdgeAligned, bluePercent);
    /* PWM0_X1 is edge-aligned; its duty compare is VAL0. */
    PWM_SetVALxValue(FLEXPWM0, kPWM_Module_1, kPWM_ValueRegister_0, greenPulse);
    PWM_SetPwmLdok(FLEXPWM0,
                   (1U << (uint8_t)kPWM_Module_0) |
                       (1U << (uint8_t)kPWM_Module_1),
                   true);
    s_bluePercent = bluePercent;
    s_greenPercent = greenPercent;
}

bool LED_PWM_SIM_Init(void)
{
    pwm_config_t config;
    pwm_signal_param_t blueSignal = {
        .pwmChannel = kPWM_PwmA,
        .dutyCyclePercent = 0U,
        .level = kPWM_LowTrue,
        .deadtimeValue = 0U,
        .faultState = kPWM_PwmFaultState0,
        .pwmchannelenable = true,
    };
    pwm_signal_param_t greenSignal = {
        .pwmChannel = kPWM_PwmX,
        .dutyCyclePercent = 0U,
        .level = kPWM_LowTrue,
        .deadtimeValue = 0U,
        .faultState = kPWM_PwmFaultState0,
        .pwmchannelenable = true,
    };
    uint32_t pwmClockHz;

    if (s_initialized)
    {
        return true;
    }

    CLOCK_EnableClock(kCLOCK_GateFLEXPWM0);
    RESET_ReleasePeripheralReset(kFLEXPWM0_RST_SHIFT_RSTn);
    PORT_SetPinMux(PORT3, LED_PWM_BLUE_PIN, kPORT_MuxAlt0);
    PORT_SetPinMux(PORT3, LED_PWM_GREEN_PIN, kPORT_MuxAlt0);
    PORT_SetPinMux(PORT3, LED_PWM_RED_PIN, kPORT_MuxAlt0);
    set_gpio_leds(0U);

    PWM_GetDefaultConfig(&config);
    config.enableDebugMode = true;
    if ((PWM_Init(FLEXPWM0, kPWM_Module_0, &config) != kStatus_Success) ||
        (PWM_Init(FLEXPWM0, kPWM_Module_1, &config) != kStatus_Success))
    {
        return false;
    }

    /* Unused fault inputs default to disabling FlexPWM outputs on this device. */
    FLEXPWM0->SM[kPWM_Module_0].DISMAP[0] = 0U;
    FLEXPWM0->SM[kPWM_Module_1].DISMAP[0] = 0U;

    pwmClockHz = CLOCK_GetFreq(kCLOCK_BusClk);
    if ((pwmClockHz == 0U) ||
        (PWM_SetupPwm(FLEXPWM0, kPWM_Module_0, &blueSignal, 1U,
                      kPWM_EdgeAligned, LED_PWM_FREQUENCY_HZ,
                      pwmClockHz) != kStatus_Success) ||
        (PWM_SetupPwm(FLEXPWM0, kPWM_Module_1, &greenSignal, 1U,
                      kPWM_EdgeAligned, LED_PWM_FREQUENCY_HZ,
                      pwmClockHz) != kStatus_Success))
    {
        return false;
    }

    PWM_StartTimer(FLEXPWM0,
                   (1U << (uint8_t)kPWM_Module_0) |
                       (1U << (uint8_t)kPWM_Module_1));
    s_initialized = true;
    return true;
}

void LED_PWM_SIM_ShowStatus(bool red, bool green, bool blue)
{
    uint32_t activeLowPins = 0U;

    if (!s_initialized)
    {
        return;
    }

    if (s_motorPwmActive)
    {
        set_motor_pwm(0U, 0U);
        GPIO_PortSet(GPIO3, LED_PWM_RGB_MASK);
        PORT_SetPinMux(PORT3, LED_PWM_BLUE_PIN, kPORT_MuxAlt0);
        PORT_SetPinMux(PORT3, LED_PWM_GREEN_PIN, kPORT_MuxAlt0);
        s_motorPwmActive = false;
        s_statusPins = ~LED_PWM_RGB_MASK;
    }

    if (red) activeLowPins |= LED_PWM_RED_MASK;
    if (green) activeLowPins |= LED_PWM_GREEN_MASK;
    if (blue) activeLowPins |= LED_PWM_BLUE_MASK;

    if (activeLowPins != s_statusPins)
    {
        set_gpio_leds(activeLowPins);
    }
}

void LED_PWM_SIM_ShowMotors(const motor_outputs_t *motors)
{
    uint32_t average;
    uint32_t leftSum;
    uint32_t rightSum;
    uint32_t differential;
    uint32_t brightness;
    uint8_t bluePercent;
    uint8_t greenPercent;

    if (!s_initialized || (motors == NULL))
    {
        return;
    }

    if ((motors->m1 > 1000U) || (motors->m2 > 1000U) ||
        (motors->m3 > 1000U) || (motors->m4 > 1000U))
    {
        LED_PWM_SIM_ShowStatus(true, false, false);
        return;
    }

    leftSum = motors->m1 + motors->m4;
    rightSum = motors->m2 + motors->m3;
    average = (leftSum + rightSum) / 4U;
    brightness = LED_PWM_MIN_ARMED_BRIGHTNESS +
                 scale_motor_percent(average, 100U - LED_PWM_MIN_ARMED_BRIGHTNESS);

    if (leftSum > rightSum)
    {
        differential = leftSum - rightSum;
        if (differential > LED_PWM_DIFFERENTIAL_FULL_SCALE)
        {
            differential = LED_PWM_DIFFERENTIAL_FULL_SCALE;
        }
        bluePercent = scale_motor_percent(differential, brightness);
        greenPercent = (uint8_t)(brightness - bluePercent);
    }
    else
    {
        differential = rightSum - leftSum;
        if (differential > LED_PWM_DIFFERENTIAL_FULL_SCALE)
        {
            differential = LED_PWM_DIFFERENTIAL_FULL_SCALE;
        }
        bluePercent = 0U;
        greenPercent = (uint8_t)(
            brightness + scale_motor_percent(differential, 100U - brightness)
        );
    }

    if (!s_motorPwmActive)
    {
        GPIO_PortSet(GPIO3, LED_PWM_RGB_MASK);
        PORT_SetPinMux(PORT3, LED_PWM_BLUE_PIN, kPORT_MuxAlt5);
        PORT_SetPinMux(PORT3, LED_PWM_GREEN_PIN, kPORT_MuxAlt5);
        s_motorPwmActive = true;
    }

    if ((bluePercent != s_bluePercent) || (greenPercent != s_greenPercent))
    {
        set_motor_pwm(bluePercent, greenPercent);
    }
}
