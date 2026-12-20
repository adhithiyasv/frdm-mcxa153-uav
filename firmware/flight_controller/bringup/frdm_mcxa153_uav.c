#include "app.h"
#include "fsl_common.h"
#include "fsl_gpio.h"
#include "fsl_port.h"
#include "fsl_pwm.h"
#include "flight_controller.h"
#include "hil_protocol.h"
#include "led_pwm_sim.h"
#include "protocol.h"
#include "self_test.h"
#include "system_time.h"
#include "uart.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define RX_BYTES_PER_ITERATION 64U

static flight_controller_t s_controller;
static char s_rxLine[PROTOCOL_LINE_MAX];
static uint32_t s_rxLength;
static uint8_t s_hilFrame[HIL_FRAME_MAX];
static uint32_t s_hilFrameLength;
static uint32_t s_hilExpectedLength;
static bool s_hilFrameActive;
static bool s_rxOverflow;
static bool s_rxDiscarding;
static bool s_receivedFirstLine;
static uint32_t s_hilPartialStartCycles;
static char s_lastControllerState[16];
static bool s_haveImuDiagnostics;
static bool s_lastCalibrated;
static uint16_t s_lastCalibrationCount;
static uint32_t s_lastCalibrationRestarts;
static int32_t s_lastFilterTau;
static int32_t s_lastGyroBiasX;
static int32_t s_lastGyroBiasY;
static int32_t s_lastGyroBiasZ;

static void fault_safe_halt(void)
{
    const uint32_t rgbMask = (1UL << 12U) | (1UL << 13U) | (1UL << 0U);

    __disable_irq();
    FLEXPWM0->OUTEN = 0U;
    PORT_SetPinMux(PORT3, 12U, kPORT_MuxAlt0);
    PORT_SetPinMux(PORT3, 13U, kPORT_MuxAlt0);
    PORT_SetPinMux(PORT3, 0U, kPORT_MuxAlt0);
    GPIO_PortSet(GPIO3, rgbMask);
    GPIO_PortClear(GPIO3, 1UL << 12U);
    for (;;)
    {
        __NOP();
    }
}

void HardFault_Handler(void)
{
    fault_safe_halt();
}

void MemManage_Handler(void)
{
    fault_safe_halt();
}

void BusFault_Handler(void)
{
    fault_safe_halt();
}

void UsageFault_Handler(void)
{
    fault_safe_halt();
}

static void update_status_led(void)
{
    /* Keep a recovered fault visible until the controller successfully rearms. */
    if ((s_controller.signalStatus == FLIGHT_SIGNAL_STALE) ||
        (s_controller.signalStatus == FLIGHT_SIGNAL_FAILSAFE) ||
        s_controller.failsafe.latched ||
        (!FLIGHT_CONTROLLER_IsArmed(&s_controller) &&
         (s_controller.failsafe.reason != FAILSAFE_OK) &&
         (s_controller.failsafe.reason != FAILSAFE_NOT_ARMED)))
    {
        LED_PWM_SIM_ShowStatus(true, false, false);
    }
    else if (FLIGHT_CONTROLLER_IsArmed(&s_controller))
    {
        motor_outputs_t motors;
        FLIGHT_CONTROLLER_GetMotorOutputs(&s_controller, &motors);
        LED_PWM_SIM_ShowMotors(&motors);
    }
    else
    {
        /* Blue is ready/disarmed; green means waiting or calibrating. */
        LED_PWM_SIM_ShowStatus(
            false,
            s_controller.signalStatus != FLIGHT_SIGNAL_OK,
            s_controller.signalStatus == FLIGHT_SIGNAL_OK
        );
    }
}

static const char *signal_name(flight_signal_status_t status)
{
    switch (status)
    {
        case FLIGHT_SIGNAL_CALIBRATING: return "CALIBRATING";
        case FLIGHT_SIGNAL_OK: return "OK";
        case FLIGHT_SIGNAL_STALE: return "STALE";
        case FLIGHT_SIGNAL_FAILSAFE: return "FAILSAFE";
        default: return "WAITING";
    }
}

static const char *controller_state_name(const flight_controller_t *controller)
{
    if (controller->failsafe.latched &&
        (controller->failsafe.reason == FAILSAFE_EMERGENCY_STOP))
    {
        return "ESTOP";
    }
    if (controller->signalStatus == FLIGHT_SIGNAL_FAILSAFE) return "FAILSAFE";
    if (controller->signalStatus == FLIGHT_SIGNAL_STALE) return "STALE";
    if (controller->signalStatus == FLIGHT_SIGNAL_CALIBRATING) return "CALIBRATING";
    if (controller->signalStatus == FLIGHT_SIGNAL_WAITING) return "WAITING";
    return FLIGHT_CONTROLLER_IsArmed(controller) ? "ARMED" : "DISARMED";
}

static int32_t fixed_point_2(float value)
{
    float scaled = value * 100.0f;
    if (!isfinite(scaled))
    {
        return 0;
    }
    if (scaled > 2000000000.0f) return 2000000000;
    if (scaled < -2000000000.0f) return -2000000000;
    return (int32_t)((scaled >= 0.0f) ? (scaled + 0.5f) : (scaled - 0.5f));
}

static void format_fixed_2(int32_t value, char *buffer, size_t capacity)
{
    uint32_t magnitude;
    uint32_t whole;
    uint32_t fraction;

    if (value < 0)
    {
        magnitude = (uint32_t)(-(value + 1)) + 1U;
        whole = magnitude / 100U;
        fraction = magnitude % 100U;
        (void)snprintf(buffer, capacity, "-%lu.%02lu",
                       (unsigned long)whole, (unsigned long)fraction);
    }
    else
    {
        magnitude = (uint32_t)value;
        whole = magnitude / 100U;
        fraction = magnitude % 100U;
        (void)snprintf(buffer, capacity, "%lu.%02lu",
                       (unsigned long)whole, (unsigned long)fraction);
    }
}

static bool send_line(const char *line)
{
    if (!UART_WriteLine(line))
    {
        FLIGHT_CONTROLLER_HandleInvalid(&s_controller);
        return false;
    }
    return true;
}

static void send_error(const char *code, const char *description)
{
    char line[PROTOCOL_LINE_MAX];
    (void)snprintf(line, sizeof(line), "ERROR,%s,%s", code, description);
    (void)send_line(line);
}

static void send_status(void)
{
    char line[PROTOCOL_LINE_MAX];
    const char *state;

    (void)snprintf(line, sizeof(line), "STATUS,%u,%u,%s",
                   FLIGHT_CONTROLLER_IsArmed(&s_controller) ? 1U : 0U,
                   s_controller.dataValid ? 1U : 0U,
                   signal_name(s_controller.signalStatus));
    (void)send_line(line);
    state = controller_state_name(&s_controller);
    if (strcmp(state, s_lastControllerState) != 0)
    {
        (void)snprintf(line, sizeof(line), "STATE,%s", state);
        if (send_line(line))
        {
            (void)snprintf(s_lastControllerState, sizeof(s_lastControllerState), "%s", state);
        }
    }
}

static void send_uart_diagnostics(void)
{
    char line[PROTOCOL_LINE_MAX];
    uart_diagnostics_t diagnostics;

    if (!UART_GetDiagnostics(&diagnostics))
    {
        return;
    }

    (void)snprintf(line, sizeof(line), "UART_DIAG,%lu,%lu,%lu,%lu,%lu",
                   (unsigned long)diagnostics.overrun_errors,
                   (unsigned long)diagnostics.framing_errors,
                   (unsigned long)diagnostics.noise_errors,
                   (unsigned long)diagnostics.parity_errors,
                   (unsigned long)diagnostics.software_overflows);
    (void)send_line(line);
}

static bool send_motor_telemetry(void)
{
    char line[PROTOCOL_LINE_MAX];
    motor_outputs_t motors;

    FLIGHT_CONTROLLER_GetMotorOutputs(&s_controller, &motors);
    (void)snprintf(line, sizeof(line), "MOTOR,%lu,%u,%u,%u,%u",
                   (unsigned long)s_controller.lastSequence,
                   motors.m1, motors.m2, motors.m3, motors.m4);
    return send_line(line);
}

static void send_controller_snapshot(void)
{
    send_status();
    (void)send_motor_telemetry();
}

static void send_imu_diagnostics(void)
{
    char line[PROTOCOL_LINE_MAX];
    char filterTauText[24];
    char biasX[24];
    char biasY[24];
    char biasZ[24];
    int32_t filterTau = fixed_point_2(s_controller.imu.filter_tau_s);
    int32_t gyroBiasX = fixed_point_2(s_controller.imu.gyro_bias_x);
    int32_t gyroBiasY = fixed_point_2(s_controller.imu.gyro_bias_y);
    int32_t gyroBiasZ = fixed_point_2(s_controller.imu.gyro_bias_z);
    bool calibrated = s_controller.imu.calibrated;

    if (s_haveImuDiagnostics && (calibrated == s_lastCalibrated) &&
        (s_controller.imu.calibration_count == s_lastCalibrationCount) &&
        (s_controller.imu.calibration_restarts == s_lastCalibrationRestarts) &&
        (filterTau == s_lastFilterTau) && (gyroBiasX == s_lastGyroBiasX) &&
        (gyroBiasY == s_lastGyroBiasY) && (gyroBiasZ == s_lastGyroBiasZ))
    {
        return;
    }

    format_fixed_2(filterTau, filterTauText, sizeof(filterTauText));
    format_fixed_2(gyroBiasX, biasX, sizeof(biasX));
    format_fixed_2(gyroBiasY, biasY, sizeof(biasY));
    format_fixed_2(gyroBiasZ, biasZ, sizeof(biasZ));
    (void)snprintf(line, sizeof(line), "IMU_DIAG,%lu,%u,%u,%lu,%s,%s,%s,%s",
                   (unsigned long)s_controller.lastSequence,
                   calibrated ? 1U : 0U,
                   s_controller.imu.calibration_count,
                   (unsigned long)s_controller.imu.calibration_restarts,
                   filterTauText, biasX, biasY, biasZ);
    if (send_line(line))
    {
        s_haveImuDiagnostics = true;
        s_lastCalibrated = calibrated;
        s_lastCalibrationCount = s_controller.imu.calibration_count;
        s_lastCalibrationRestarts = s_controller.imu.calibration_restarts;
        s_lastFilterTau = filterTau;
        s_lastGyroBiasX = gyroBiasX;
        s_lastGyroBiasY = gyroBiasY;
        s_lastGyroBiasZ = gyroBiasZ;
    }
}

static void send_telemetry(void)
{
    char line[PROTOCOL_LINE_MAX];
    char roll[24];
    char pitch[24];
    char yaw[24];
    char throttle[24];

    format_fixed_2(fixed_point_2(s_controller.attitude.roll_deg), roll, sizeof(roll));
    format_fixed_2(fixed_point_2(s_controller.attitude.pitch_deg), pitch, sizeof(pitch));
    format_fixed_2(fixed_point_2(s_controller.attitude.yaw_deg), yaw, sizeof(yaw));
    format_fixed_2(fixed_point_2(s_controller.setpoint.throttle), throttle, sizeof(throttle));

    (void)snprintf(line, sizeof(line), "ATTITUDE,%lu,%s,%s,%s",
                   (unsigned long)s_controller.lastSequence, roll, pitch, yaw);
    if (!send_line(line)) return;

    format_fixed_2(fixed_point_2(s_controller.setpoint.roll_deg), roll, sizeof(roll));
    format_fixed_2(fixed_point_2(s_controller.setpoint.pitch_deg), pitch, sizeof(pitch));
    format_fixed_2(fixed_point_2(s_controller.setpoint.yaw_deg), yaw, sizeof(yaw));
    (void)snprintf(line, sizeof(line), "CONTROL,%lu,%s,%s,%s,%s",
                   (unsigned long)s_controller.lastSequence, roll, pitch, yaw, throttle);
    if (!send_line(line)) return;

    if (!send_motor_telemetry()) return;

    send_status();
    send_imu_diagnostics();
}

static void hil_write_u16(uint8_t *destination, uint16_t value)
{
    destination[0] = (uint8_t)(value & 0xFFU);
    destination[1] = (uint8_t)(value >> 8U);
}

static void hil_write_u32(uint8_t *destination, uint32_t value)
{
    destination[0] = (uint8_t)(value & 0xFFU);
    destination[1] = (uint8_t)((value >> 8U) & 0xFFU);
    destination[2] = (uint8_t)((value >> 16U) & 0xFFU);
    destination[3] = (uint8_t)((value >> 24U) & 0xFFU);
}

static void hil_write_i16_scaled(uint8_t *destination, float value, float scale)
{
    float scaled = value * scale;
    int32_t rounded;
    if (!isfinite(scaled))
    {
        destination[0] = 0U;
        destination[1] = 0U;
        return;
    }
    if (scaled > 32767.0f) scaled = 32767.0f;
    if (scaled < -32768.0f) scaled = -32768.0f;
    rounded = (int32_t)((scaled >= 0.0f) ? (scaled + 0.5f) : (scaled - 0.5f));
    hil_write_u16(destination, (uint16_t)(int16_t)rounded);
}

static bool send_hil_motor_telemetry(uint16_t sequence, uint32_t timestampMs)
{
    hil_packet_t packet;
    uint8_t frame[HIL_FRAME_MAX];
    uint32_t frameLength;
    motor_outputs_t motors;
    uint8_t flags = 0U;

    FLIGHT_CONTROLLER_GetMotorOutputs(&s_controller, &motors);
    memset(&packet, 0, sizeof(packet));
    packet.type = HIL_PACKET_MOTOR_TELEMETRY;
    packet.sequence = sequence;
    packet.timestamp_ms = timestampMs;
    packet.payload_length = 42U;
    hil_write_u16(&packet.payload[0], (uint16_t)motors.m1);
    hil_write_u16(&packet.payload[2], (uint16_t)motors.m2);
    hil_write_u16(&packet.payload[4], (uint16_t)motors.m3);
    hil_write_u16(&packet.payload[6], (uint16_t)motors.m4);
    if (FLIGHT_CONTROLLER_IsArmed(&s_controller))
        flags |= HIL_MOTOR_FLAG_ARMED;
    if (FLIGHT_CONTROLLER_IsCalibrated(&s_controller))
        flags |= HIL_MOTOR_FLAG_CALIBRATED;
    if (s_controller.altitudeHoldEnabled)
        flags |= HIL_MOTOR_FLAG_ALTITUDE_HOLD;
    if (s_controller.dataValid)
        flags |= HIL_MOTOR_FLAG_SENSOR_VALID;
    if (s_controller.failsafe.latched)
        flags |= HIL_MOTOR_FLAG_FAILSAFE_LATCHED;
    packet.payload[8] = flags;
    hil_write_i16_scaled(&packet.payload[9], s_controller.attitude.roll_deg, 100.0f);
    hil_write_i16_scaled(&packet.payload[11], s_controller.attitude.pitch_deg, 100.0f);
    hil_write_i16_scaled(&packet.payload[13], s_controller.attitude.yaw_deg, 100.0f);
    hil_write_i16_scaled(&packet.payload[15],
                         s_controller.lastHilGx - s_controller.imu.gyro_bias_x, 1000.0f);
    hil_write_i16_scaled(&packet.payload[17],
                         s_controller.lastHilGy - s_controller.imu.gyro_bias_y, 1000.0f);
    hil_write_i16_scaled(&packet.payload[19],
                         s_controller.lastHilGz - s_controller.imu.gyro_bias_z, 1000.0f);
    hil_write_i16_scaled(&packet.payload[21], s_controller.altitudeEstimateM, 100.0f);
    hil_write_i16_scaled(&packet.payload[23],
                         s_controller.verticalVelocityEstimateMps, 100.0f);
    packet.payload[25] = (uint8_t)s_controller.failsafe.reason;
    hil_write_u32(&packet.payload[26], s_controller.hilLastPacketReceiveCycles);
    hil_write_u32(&packet.payload[30], SystemCoreClock);
    hil_write_u16(&packet.payload[34], s_controller.hilControlPeriodUs);
    hil_write_u16(&packet.payload[36], s_controller.hilControlDurationUs);
    hil_write_u16(&packet.payload[38], s_controller.hilControlDeadlineMisses);
    hil_write_u16(&packet.payload[40], s_controller.hilFailsafeCount);
    if (HIL_Encode(&packet, frame, sizeof(frame), &frameLength))
    {
        return UART_Write(frame, frameLength);
    }
    return false;
}

static bool process_hil_frame(void)
{
    hil_packet_t packet;
    const char *errorCode = NULL;
    bool accepted;

    if (!HIL_Decode(s_hilFrame, s_hilFrameLength, &packet))
    {
        return false;
    }
    s_receivedFirstLine = true;
    accepted = FLIGHT_CONTROLLER_HandleHilPacket(
        &s_controller, &packet, SYSTEM_TIME_GetCycles(),
        SystemCoreClock / 1000U, &errorCode);
    update_status_led();
    if ((packet.type == HIL_PACKET_VIRTUAL_IMU) ||
        (accepted && ((packet.type == HIL_PACKET_COMMAND) ||
                      (packet.type == HIL_PACKET_SYNC))))
    {
        if (!send_hil_motor_telemetry(packet.sequence, packet.timestamp_ms))
        {
            FLIGHT_CONTROLLER_HandleInvalid(&s_controller);
            update_status_led();
        }
    }
    return true;
}

static void reset_hil_parser(void)
{
    s_hilFrameActive = false;
    s_hilFrameLength = 0U;
    s_hilExpectedLength = 0U;
}

static void rescan_hil_frame(void)
{
    uint8_t buffered[HIL_FRAME_MAX];
    uint32_t bufferedLength = s_hilFrameLength;
    uint32_t offset = 1U;

    memcpy(buffered, s_hilFrame, bufferedLength);
    reset_hil_parser();
    while (offset < bufferedLength)
    {
        uint32_t remaining;
        uint32_t expectedLength;
        uint8_t payloadLength;

        while ((offset < bufferedLength) && (buffered[offset] != 0xA5U))
        {
            offset++;
        }
        if (offset >= bufferedLength)
        {
            return;
        }
        remaining = bufferedLength - offset;
        if ((remaining == 1U) || (buffered[offset + 1U] != 0x5AU))
        {
            offset++;
            continue;
        }
        if (remaining < 11U)
        {
            memcpy(s_hilFrame, &buffered[offset], remaining);
            s_hilFrameLength = remaining;
            s_hilFrameActive = true;
            s_hilPartialStartCycles = SYSTEM_TIME_GetCycles();
            return;
        }
        payloadLength = buffered[offset + 10U];
        if (payloadLength > HIL_PAYLOAD_MAX)
        {
            offset++;
            continue;
        }
        expectedLength = 13U + payloadLength;
        if (remaining < expectedLength)
        {
            memcpy(s_hilFrame, &buffered[offset], remaining);
            s_hilFrameLength = remaining;
            s_hilExpectedLength = expectedLength;
            s_hilFrameActive = true;
            s_hilPartialStartCycles = SYSTEM_TIME_GetCycles();
            return;
        }

        memcpy(s_hilFrame, &buffered[offset], expectedLength);
        s_hilFrameLength = expectedLength;
        s_hilExpectedLength = expectedLength;
        s_hilFrameActive = true;
        if (process_hil_frame())
        {
            offset += expectedLength;
        }
        else
        {
            offset++;
        }
        reset_hil_parser();
    }
}

static void process_line(void)
{
    protocol_message_t message;
    const char *errorCode = "format";
    bool wasImu;

    if (s_rxOverflow)
    {
        FLIGHT_CONTROLLER_HandleInvalid(&s_controller);
        update_status_led();
        send_error("length", "line_too_long");
        send_controller_snapshot();
        return;
    }

    s_rxLine[s_rxLength] = '\0';
    s_receivedFirstLine = true;
    wasImu = (strncmp(s_rxLine, "IMU,", 4U) == 0);
    if (!PROTOCOL_Parse(s_rxLine, &message, &errorCode))
    {
        FLIGHT_CONTROLLER_HandleInvalid(&s_controller);
        update_status_led();
        send_error(errorCode, "packet_rejected");
        send_controller_snapshot();
        return;
    }

    if (!FLIGHT_CONTROLLER_HandleMessage(&s_controller, &message,
                                         SYSTEM_TIME_GetCycles(), &errorCode))
    {
        update_status_led();
        send_error(errorCode, "request_rejected");
        send_controller_snapshot();
        return;
    }

    update_status_led();

    if (wasImu)
    {
        send_telemetry();
    }
    else
    {
        send_controller_snapshot();
    }
}

static void poll_uart(void)
{
    uint32_t count;
    uint32_t now = SYSTEM_TIME_GetCycles();

    if (s_hilFrameActive &&
        ((uint32_t)(now - s_hilPartialStartCycles) >
         SYSTEM_TIME_CyclesFromMs(40U)))
    {
        reset_hil_parser();
    }

    for (count = 0U; count < RX_BYTES_PER_ITERATION; count++)
    {
        uint8_t byte;
        uart_read_result_t result = UART_ReadByte(&byte);
        if (result == UART_READ_NONE)
        {
            break;
        }
        if (result == UART_READ_ERROR)
        {
            if (s_controller.hilMode)
            {
                UART_FlushRx();
                s_rxLength = 0U;
                s_rxOverflow = false;
                s_rxDiscarding = false;
                reset_hil_parser();
                FLIGHT_CONTROLLER_HandleInvalid(&s_controller);
                update_status_led();
                continue;
            }
            s_rxLength = 0U;
            s_hilFrameLength = 0U;
            s_hilExpectedLength = 0U;
            s_hilFrameActive = false;
            s_rxOverflow = false;
            s_rxDiscarding = true;
            FLIGHT_CONTROLLER_HandleInvalid(&s_controller);
            update_status_led();
            {
                uart_diagnostics_t diagnostics;
                if (UART_GetDiagnostics(&diagnostics))
                {
                    if ((diagnostics.overrun_errors != 0U) ||
                        (diagnostics.software_overflows != 0U))
                    {
                        send_error("uart", "rx_overrun");
                    }
                    else if (diagnostics.framing_errors != 0U)
                    {
                        send_error("uart", "framing");
                    }
                    else if (diagnostics.noise_errors != 0U)
                    {
                        send_error("uart", "noise");
                    }
                    else if (diagnostics.parity_errors != 0U)
                    {
                        send_error("uart", "parity");
                    }
                    else
                    {
                        send_error("uart", "receive_error");
                    }
                }
                else
                {
                    send_error("uart", "receive_error");
                }
            }
            send_uart_diagnostics();
            send_controller_snapshot();
            continue;
        }

        if (s_rxDiscarding)
        {
            if (byte == '\n')
            {
                s_rxDiscarding = false;
                s_rxLength = 0U;
                s_rxOverflow = false;
            }
            continue;
        }

        if (s_controller.hilMode && !s_hilFrameActive)
        {
            if (byte == 0xA5U)
            {
                s_hilFrameActive = true;
                s_hilFrameLength = 1U;
                s_hilExpectedLength = 0U;
                s_hilPartialStartCycles = SYSTEM_TIME_GetCycles();
                s_hilFrame[0] = byte;
            }
            continue;
        }

        if (s_hilFrameActive)
        {
            if ((s_hilFrameLength == 1U) && (byte != 0x5AU))
            {
                s_hilFrameActive = (byte == 0xA5U);
                s_hilFrameLength = s_hilFrameActive ? 1U : 0U;
                if (s_hilFrameActive)
                {
                    s_hilPartialStartCycles = SYSTEM_TIME_GetCycles();
                    s_hilFrame[0] = 0xA5U;
                }
                continue;
            }
            if (s_hilFrameLength >= sizeof(s_hilFrame))
            {
                s_hilFrameActive = false;
                s_hilFrameLength = 0U;
                s_hilExpectedLength = 0U;
                continue;
            }
            s_hilFrame[s_hilFrameLength++] = byte;
            if (s_hilFrameLength == 11U)
            {
                if (s_hilFrame[10] > HIL_PAYLOAD_MAX)
                {
                    rescan_hil_frame();
                    continue;
                }
                s_hilExpectedLength = 13U + s_hilFrame[10];
            }
            if ((s_hilExpectedLength != 0U) &&
                (s_hilFrameLength == s_hilExpectedLength))
            {
                if (process_hil_frame())
                {
                    reset_hil_parser();
                }
                else
                {
                    rescan_hil_frame();
                }
            }
            continue;
        }

        if ((s_rxLength == 0U) && (byte == 0xA5U))
        {
            s_hilFrameActive = true;
            s_hilFrameLength = 1U;
            s_hilExpectedLength = 0U;
            s_hilPartialStartCycles = SYSTEM_TIME_GetCycles();
            s_hilFrame[0] = byte;
            continue;
        }

        if (byte == '\r')
        {
            continue;
        }

        if (byte == '\n')
        {
            if (s_rxLength > 0U || s_rxOverflow)
            {
                process_line();
            }
            s_rxLength = 0U;
            s_rxOverflow = false;
            continue;
        }

        if ((byte < 0x20U) || (byte > 0x7eU))
        {
            s_rxLength = 0U;
            s_rxOverflow = false;
            FLIGHT_CONTROLLER_HandleInvalid(&s_controller);
            update_status_led();
            send_error("format", "non_ascii_byte");
            continue;
        }

        if (s_rxLength < (PROTOCOL_LINE_MAX - 1U))
        {
            s_rxLine[s_rxLength++] = (char)byte;
        }
        else
        {
            s_rxOverflow = true;
        }
    }
}

int main(void)
{
    uint32_t lastHello;

    BOARD_InitHardware();
    FLIGHT_CONTROLLER_Init(&s_controller);

    if (!UART_Init())
    {
        while (1)
        {
            GPIO_PortToggle(BOARD_LED_GPIO, 1UL << BOARD_LED_GPIO_PIN);
            SDK_DelayAtLeastUs(250000U, SystemCoreClock);
        }
    }

    if (!LED_PWM_SIM_Init())
    {
        (void)send_line("ERROR,led_pwm_init,failed");
        while (1)
        {
            GPIO_PortToggle(BOARD_LED_GPIO, 1UL << BOARD_LED_GPIO_PIN);
            SDK_DelayAtLeastUs(100000U, SystemCoreClock);
        }
    }

    if (!SELF_TEST_Run())
    {
        char selfTestError[64];
        (void)snprintf(selfTestError, sizeof(selfTestError), "ERROR,self_test,%s",
                       SELF_TEST_GetFailureReason());
        (void)send_line(selfTestError);
        while (1)
        {
            GPIO_PortToggle(BOARD_LED_GPIO, 1UL << BOARD_LED_GPIO_PIN);
            SDK_DelayAtLeastUs(100000U, SystemCoreClock);
        }
    }

    (void)send_line("Hello from MCXA153!");
    update_status_led();
    lastHello = SYSTEM_TIME_GetCycles();

    while (1)
    {
        uint32_t now = SYSTEM_TIME_GetCycles();
        poll_uart();

        now = SYSTEM_TIME_GetCycles();
        FLIGHT_CONTROLLER_Tick(&s_controller, now, SystemCoreClock / 1000U);
        if (!s_receivedFirstLine && !s_controller.hilMode &&
            ((uint32_t)(now - lastHello) >= SYSTEM_TIME_CyclesFromMs(1000U)))
        {
            (void)send_line("Hello from MCXA153!");
            lastHello = now;
        }

        update_status_led();

        SDK_DelayAtLeastUs(50U, SystemCoreClock);
    }
}
