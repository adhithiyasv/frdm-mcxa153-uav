#include "self_test.h"

#include "failsafe.h"
#include "flight_controller.h"
#include "pilot_mapper.h"
#include "hil_protocol.h"
#include "imu_processing.h"
#include "motor_mixer.h"
#include "pid.h"
#include "protocol.h"

#include <math.h>
#include <string.h>

static const char *s_failureReason = "self_test";
static const char *s_hilFailureStage = "hil_control";
static flight_controller_t controller;
static hil_packet_t packet;
static uint8_t corruptFrame[HIL_FRAME_MAX];
static hil_packet_t decoded;

static void hil_test_reset(void)
{
    (void)memset(&controller, 0, sizeof(controller));
    (void)memset(&packet, 0, sizeof(packet));
    (void)memset(corruptFrame, 0, sizeof(corruptFrame));
    (void)memset(&decoded, 0, sizeof(decoded));
    FLIGHT_CONTROLLER_Init(&controller);
}

const char *SELF_TEST_GetFailureReason(void)
{
    return s_failureReason;
}

static bool near(float actual, float expected, float tolerance)
{
    return isfinite(actual) && (fabsf(actual - expected) <= tolerance);
}

static void hil_store_i32(uint8_t *destination, int32_t value)
{
    uint32_t bits = (uint32_t)value;
    destination[0] = (uint8_t)(bits & 0xFFU);
    destination[1] = (uint8_t)((bits >> 8U) & 0xFFU);
    destination[2] = (uint8_t)((bits >> 16U) & 0xFFU);
    destination[3] = (uint8_t)((bits >> 24U) & 0xFFU);
}

static void hil_store_u16(uint8_t *destination, uint16_t value)
{
    destination[0] = (uint8_t)(value & 0xFFU);
    destination[1] = (uint8_t)(value >> 8U);
}

static bool hil_arm_sync_gate_test(void)
{
    const char *errorCode = NULL;
    uint32_t index;
    uint32_t corruptLength;

    s_hilFailureStage = "hil_arm_sync_gate_sync";
    hil_test_reset();
    packet.type = HIL_PACKET_SYNC;
    if (!FLIGHT_CONTROLLER_HandleHilPacket(&controller, &packet, 0U, 1000U,
                                            &errorCode))
    {
        return false;
    }

    packet.type = HIL_PACKET_VIRTUAL_IMU;
    packet.payload_length = 28U;
    hil_store_i32(&packet.payload[0], 0);
    hil_store_i32(&packet.payload[4], 0);
    hil_store_i32(&packet.payload[8], -9807);
    hil_store_i32(&packet.payload[12], 0);
    hil_store_i32(&packet.payload[16], 0);
    hil_store_i32(&packet.payload[20], 0);
    hil_store_i32(&packet.payload[24], 101325);
    for (index = 0U; index < 10U; index++)
    {
        packet.sequence = (uint16_t)index;
        packet.timestamp_ms = (index + 1U) * 10U;
        if (!FLIGHT_CONTROLLER_HandleHilPacket(&controller, &packet,
                (index + 1U) * 10000U, 1000U, &errorCode))
        {
            return false;
        }
    }
    if (!FLIGHT_CONTROLLER_IsCalibrated(&controller))
    {
        s_hilFailureStage = "hil_arm_sync_gate_calibration";
        return false;
    }

    packet.type = HIL_PACKET_PILOT_SETPOINT;
    packet.sequence = 10U;
    packet.timestamp_ms = 100U;
    packet.payload_length = 9U;
    hil_store_u16(&packet.payload[0], 0U);
    hil_store_u16(&packet.payload[2], 0U);
    hil_store_u16(&packet.payload[4], 0U);
    hil_store_u16(&packet.payload[6], 600U);
    packet.payload[8] = 0U;
    if (!FLIGHT_CONTROLLER_HandleHilPacket(&controller, &packet, 100000U,
                                            1000U, &errorCode))
    {
        return false;
    }
    packet.type = HIL_PACKET_COMMAND;
    packet.sequence = 11U;
    packet.payload_length = 1U;
    packet.payload[0] = HIL_COMMAND_ARM;
    if (FLIGHT_CONTROLLER_HandleHilPacket(&controller, &packet, 100001U,
                                           1000U, &errorCode) ||
        FLIGHT_CONTROLLER_IsArmed(&controller) ||
        (errorCode == NULL) ||
        (strcmp(errorCode, "throttle_above_5_percent") != 0))
    {
        s_hilFailureStage = "hil_high_throttle_arm_rejected";
        return false;
    }

    (void)memset(&packet, 0, sizeof(packet));
    packet.type = HIL_PACKET_PILOT_SETPOINT;
    packet.sequence = 12U;
    packet.timestamp_ms = 101U;
    packet.payload_length = 9U;
    hil_store_u16(&packet.payload[6], 200U);
    packet.payload[8] = HIL_PILOT_FLAG_ALTITUDE_HOLD;
    if (!FLIGHT_CONTROLLER_HandleHilPacket(&controller, &packet, 100002U,
                                            1000U, &errorCode))
    {
        return false;
    }
    controller.setpoint.throttle = 0.06f;
    controller.throttle = 0.06f;
    packet.type = HIL_PACKET_COMMAND;
    packet.payload_length = 1U;
    packet.payload[0] = HIL_COMMAND_ARM;
    packet.sequence = 13U;
    if (FLIGHT_CONTROLLER_HandleHilPacket(&controller, &packet, 100003U,
                                            1000U, &errorCode) ||
        FLIGHT_CONTROLLER_IsArmed(&controller) ||
        (errorCode == NULL) ||
        (strcmp(errorCode, "throttle_above_5_percent") != 0) ||
        !near(controller.altitudeTargetM, 2.0f, 0.001f) ||
        !near(controller.setpoint.throttle, 0.06f, 0.001f) ||
        !near(controller.throttle, 0.06f, 0.001f))
    {
        s_hilFailureStage = "hil_altitude_hold_throttle_arm_rejected";
        return false;
    }

    (void)memset(&packet, 0, sizeof(packet));
    packet.type = HIL_PACKET_PILOT_SETPOINT;
    packet.sequence = 14U;
    packet.timestamp_ms = 102U;
    packet.payload_length = 9U;
    hil_store_u16(&packet.payload[6], 50U);
    if (!FLIGHT_CONTROLLER_HandleHilPacket(&controller, &packet, 100004U,
                                            1000U, &errorCode))
    {
        return false;
    }
    packet.type = HIL_PACKET_COMMAND;
    packet.sequence = 15U;
    packet.payload_length = 1U;
    packet.payload[0] = HIL_COMMAND_ARM;
    if (!FLIGHT_CONTROLLER_HandleHilPacket(&controller, &packet, 100005U,
                                            1000U, &errorCode) ||
        !FLIGHT_CONTROLLER_IsArmed(&controller))
    {
        s_hilFailureStage = "hil_low_throttle_arm";
        return false;
    }

    (void)memset(&packet, 0, sizeof(packet));
    packet.type = HIL_PACKET_PILOT_SETPOINT;
    packet.sequence = 16U;
    packet.timestamp_ms = 103U;
    packet.payload_length = 9U;
    hil_store_u16(&packet.payload[6], 500U);
    if (!FLIGHT_CONTROLLER_HandleHilPacket(&controller, &packet, 100006U,
                                            1000U, &errorCode))
    {
        return false;
    }
    packet.type = HIL_PACKET_VIRTUAL_IMU;
    packet.sequence = 10U;
    packet.timestamp_ms = 110U;
    packet.payload_length = 28U;
    hil_store_i32(&packet.payload[0], 0);
    hil_store_i32(&packet.payload[4], 0);
    hil_store_i32(&packet.payload[8], -9807);
    hil_store_i32(&packet.payload[12], 0);
    hil_store_i32(&packet.payload[16], 0);
    hil_store_i32(&packet.payload[20], 0);
    hil_store_i32(&packet.payload[24], 101325);
    if (!FLIGHT_CONTROLLER_HandleHilPacket(&controller, &packet, 110000U,
                                            1000U, &errorCode) ||
        (controller.motors.m1 == 0U) || (controller.motors.m2 == 0U) ||
        (controller.motors.m3 == 0U) || (controller.motors.m4 == 0U))
    {
        s_hilFailureStage = "hil_sync_motors_active_before_sync";
        return false;
    }

    (void)memset(&packet, 0, sizeof(packet));
    packet.type = HIL_PACKET_SYNC;
    packet.payload_length = 0U;
    if (!FLIGHT_CONTROLLER_HandleHilPacket(&controller, &packet, 110001U,
                                            1000U, &errorCode) ||
        FLIGHT_CONTROLLER_IsArmed(&controller) ||
        (controller.motors.m1 != 0U) || (controller.motors.m2 != 0U) ||
        (controller.motors.m3 != 0U) || (controller.motors.m4 != 0U))
    {
        s_hilFailureStage = "hil_sync_motor_zero";
        return false;
    }

    corruptLength = 13U;
    (void)memset(corruptFrame, 0, corruptLength);
    if (HIL_Decode(corruptFrame, corruptLength, &decoded))
    {
        s_hilFailureStage = "hil_corrupt_frame_rejected";
        return false;
    }
    packet.type = HIL_PACKET_SYNC;
    packet.payload_length = 0U;
    if (!HIL_Encode(&packet, corruptFrame, sizeof(corruptFrame), &corruptLength) ||
        !HIL_Decode(corruptFrame, corruptLength, &decoded) ||
        (decoded.type != HIL_PACKET_SYNC))
    {
        s_hilFailureStage = "hil_valid_frame_after_corrupt";
        return false;
    }
    return true;
}

static bool hil_sensor_axis_mapping_test(void)
{
    const char *errorCode = NULL;
    uint32_t index;

    hil_test_reset();
    packet.type = HIL_PACKET_SYNC;
    if (!FLIGHT_CONTROLLER_HandleHilPacket(&controller, &packet, 0U, 1000U,
                                            &errorCode))
    {
        return false;
    }

    packet.type = HIL_PACKET_VIRTUAL_IMU;
    packet.payload_length = 28U;
    hil_store_i32(&packet.payload[0], 0);
    hil_store_i32(&packet.payload[4], 0);
    hil_store_i32(&packet.payload[8], -9807);
    hil_store_i32(&packet.payload[12], 0);
    hil_store_i32(&packet.payload[16], 0);
    hil_store_i32(&packet.payload[20], 0);
    hil_store_i32(&packet.payload[24], 101325);
    for (index = 0U; index < 10U; index++)
    {
        packet.sequence = (uint16_t)index;
        packet.timestamp_ms = (index + 1U) * 10U;
        if (!FLIGHT_CONTROLLER_HandleHilPacket(&controller, &packet,
                (index + 1U) * 10000U, 1000U, &errorCode))
        {
            return false;
        }
    }
    if (!FLIGHT_CONTROLLER_IsCalibrated(&controller))
    {
        return false;
    }

    hil_store_i32(&packet.payload[0], 1702);
    hil_store_i32(&packet.payload[4], -1702);
    hil_store_i32(&packet.payload[8], -9507);
    for (index = 0U; index < 100U; index++)
    {
        packet.sequence = (uint16_t)(10U + index);
        packet.timestamp_ms = (11U + index) * 10U;
        if (!FLIGHT_CONTROLLER_HandleHilPacket(&controller, &packet,
                (11U + index) * 10000U, 1000U, &errorCode))
        {
            return false;
        }
    }

    return (controller.attitude.roll_deg > 5.0f) &&
           (controller.attitude.pitch_deg > 5.0f);
}

static bool hil_control_test(void)
{
    motor_outputs_t reportedMotors;
    const char *errorCode;
    uint32_t index;
    uint32_t initial_roll_delta;
    uint32_t final_roll_delta;

    s_hilFailureStage = "hil_sync";
    hil_test_reset();
    packet.type = HIL_PACKET_SYNC;
    if (!FLIGHT_CONTROLLER_HandleHilPacket(&controller, &packet, 0U, 1000U,
                                            &errorCode))
    {
        return false;
    }

    s_hilFailureStage = "hil_calibration_packet";
    packet.type = HIL_PACKET_VIRTUAL_IMU;
    packet.payload_length = 28U;
    hil_store_i32(&packet.payload[0], 0);
    hil_store_i32(&packet.payload[4], 0);
    hil_store_i32(&packet.payload[8], -9807);
    hil_store_i32(&packet.payload[12], 0);
    hil_store_i32(&packet.payload[16], 0);
    hil_store_i32(&packet.payload[20], 0);
    hil_store_i32(&packet.payload[24], 101325);
    for (index = 0U; index < 10U; index++)
    {
        packet.sequence = (uint16_t)index;
        packet.timestamp_ms = (index + 1U) * 10U;
        if (!FLIGHT_CONTROLLER_HandleHilPacket(&controller, &packet,
                (index + 1U) * 10000U, 1000U, &errorCode))
        {
            return false;
        }
    }
    s_hilFailureStage = "hil_calibration";
    if (!FLIGHT_CONTROLLER_IsCalibrated(&controller))
    {
        return false;
    }

    s_hilFailureStage = "hil_pilot";
    packet.type = HIL_PACKET_PILOT_SETPOINT;
    packet.sequence = 0U;
    packet.timestamp_ms = 100U;
    packet.payload_length = 9U;
    hil_store_u16(&packet.payload[0], 1000U);
    hil_store_u16(&packet.payload[2], 0U);
    hil_store_u16(&packet.payload[4], 0U);
    hil_store_u16(&packet.payload[6], 0U);
    packet.payload[8] = 0U;
    if (!FLIGHT_CONTROLLER_HandleHilPacket(&controller, &packet, 100000U,
                                            1000U, &errorCode))
    {
        return false;
    }

    s_hilFailureStage = "hil_arm";
    packet.type = HIL_PACKET_COMMAND;
    packet.sequence = 1U;
    packet.payload_length = 1U;
    packet.payload[0] = HIL_COMMAND_ARM;
    if (!FLIGHT_CONTROLLER_HandleHilPacket(&controller, &packet, 100001U,
                                            1000U, &errorCode) ||
        !FLIGHT_CONTROLLER_IsArmed(&controller))
    {
        return false;
    }

    s_hilFailureStage = "hil_post_arm_throttle";
    (void)memset(&packet, 0, sizeof(packet));
    packet.type = HIL_PACKET_PILOT_SETPOINT;
    packet.sequence = 2U;
    packet.timestamp_ms = 101U;
    packet.payload_length = 9U;
    hil_store_u16(&packet.payload[0], 1000U);
    hil_store_u16(&packet.payload[6], 700U);
    if (!FLIGHT_CONTROLLER_HandleHilPacket(&controller, &packet, 100002U,
                                            1000U, &errorCode))
    {
        return false;
    }

    s_hilFailureStage = "hil_neutral_sensor";
    packet.type = HIL_PACKET_VIRTUAL_IMU;
    packet.sequence = 10U;
    packet.timestamp_ms = 110U;
    packet.payload_length = 28U;
    hil_store_i32(&packet.payload[0], 0);
    hil_store_i32(&packet.payload[4], 0);
    hil_store_i32(&packet.payload[8], -9807);
    hil_store_i32(&packet.payload[12], 0);
    hil_store_i32(&packet.payload[16], 0);
    hil_store_i32(&packet.payload[20], 0);
    hil_store_i32(&packet.payload[24], 101325);
    if (!FLIGHT_CONTROLLER_HandleHilPacket(&controller, &packet, 110000U,
                                            1000U, &errorCode))
    {
        s_hilFailureStage = errorCode != NULL ? errorCode : "hil_sensor_rejected";
        return false;
    }
    if (!FLIGHT_CONTROLLER_IsArmed(&controller))
    {
        s_hilFailureStage = "hil_disarmed_after_sensor";
        return false;
    }
    s_hilFailureStage = "hil_roll_sign";
    if ((controller.motors.m1 <= controller.motors.m2) ||
        (controller.motors.m4 <= controller.motors.m3))
    {
        return false;
    }
    FLIGHT_CONTROLLER_GetMotorOutputs(&controller, &reportedMotors);
    if ((reportedMotors.m1 != controller.motors.m1) ||
        (reportedMotors.m2 != controller.motors.m2) ||
        (reportedMotors.m3 != controller.motors.m3) ||
        (reportedMotors.m4 != controller.motors.m4))
    {
        return false;
    }
    initial_roll_delta = (uint32_t)(controller.motors.m1 - controller.motors.m2);

    s_hilFailureStage = "hil_tilt_sensor";
    hil_store_i32(&packet.payload[4], -1702);
    hil_store_i32(&packet.payload[8], -9658);
    for (index = 0U; index < 100U; index++)
    {
        s_hilFailureStage = index < 10U ? "hil_tilt_0_9" :
                            index < 50U ? "hil_tilt_10_49" : "hil_tilt_50_99";
        packet.sequence = (uint16_t)(11U + index);
        packet.timestamp_ms = 120U + index * 10U;
        if (!FLIGHT_CONTROLLER_HandleHilPacket(&controller, &packet,
                120000U + index * 10000U, 1000U, &errorCode))
        {
            if (errorCode != NULL && strcmp(errorCode, "sensor_invalid") != 0)
            {
                s_hilFailureStage = errorCode;
            }
            return false;
        }
    }
    final_roll_delta = controller.motors.m1 > controller.motors.m2 ?
        (uint32_t)(controller.motors.m1 - controller.motors.m2) :
        (uint32_t)(controller.motors.m2 - controller.motors.m1);
    s_hilFailureStage = "hil_attitude_response";
    if ((controller.attitude.roll_deg < 5.0f) ||
        (final_roll_delta >= initial_roll_delta))
    {
        return false;
    }

    s_hilFailureStage = "hil_barometer_estimate";
    packet.type = HIL_PACKET_PILOT_SETPOINT;
    packet.sequence = 3U;
    packet.timestamp_ms = 1110U;
    packet.payload_length = 9U;
    hil_store_u16(&packet.payload[0], 0U);
    hil_store_u16(&packet.payload[2], 0U);
    hil_store_u16(&packet.payload[4], 0U);
    hil_store_u16(&packet.payload[6], 200U);
    packet.payload[8] = HIL_PILOT_FLAG_ALTITUDE_HOLD;
    if (!FLIGHT_CONTROLLER_HandleHilPacket(&controller, &packet, 1110010U,
                                            1000U, &errorCode))
    {
        return false;
    }
    packet.type = HIL_PACKET_VIRTUAL_IMU;
    packet.sequence = 111U;
    packet.timestamp_ms = 1120U;
    packet.payload_length = 28U;
    hil_store_i32(&packet.payload[0], 0);
    hil_store_i32(&packet.payload[4], -1702);
    hil_store_i32(&packet.payload[8], -9658);
    hil_store_i32(&packet.payload[24], 101321);
    if (!FLIGHT_CONTROLLER_HandleHilPacket(&controller, &packet, 1120000U,
                                            1000U, &errorCode) ||
        !controller.altitudeHoldEnabled ||
        !near(controller.altitudeTargetM, 2.0f, 0.001f) ||
        !near(controller.altitudeEstimateM, 0.33f, 0.1f) ||
        (controller.verticalVelocityEstimateMps <= 0.0f) ||
        (controller.motors.m1 == 0U && controller.motors.m2 == 0U &&
         controller.motors.m3 == 0U && controller.motors.m4 == 0U))
    {
        return false;
    }

    s_hilFailureStage = "hil_estop";
    packet.type = HIL_PACKET_COMMAND;
    packet.sequence = 2U;
    packet.payload_length = 1U;
    packet.payload[0] = HIL_COMMAND_ESTOP;
    if (!FLIGHT_CONTROLLER_HandleHilPacket(&controller, &packet, 1120000U,
                                            1000U, &errorCode) ||
        FLIGHT_CONTROLLER_IsArmed(&controller) ||
        (controller.motors.m1 != 0U) || (controller.motors.m2 != 0U) ||
        (controller.motors.m3 != 0U) || (controller.motors.m4 != 0U))
    {
        return false;
    }
    s_hilFailureStage = "hil_reset";
    packet.sequence = 2U;
    packet.payload[0] = HIL_COMMAND_RESET;
    if (FLIGHT_CONTROLLER_HandleHilPacket(&controller, &packet, 1120010U,
                                           1000U, &errorCode) ||
        (errorCode == NULL) ||
        (strcmp(errorCode, "command_sequence") != 0))
    {
        s_hilFailureStage = "hil_stale_reset_rejected";
        return false;
    }
    s_hilFailureStage = "hil_reset_150ms";
    packet.sequence = 3U;
    packet.payload[0] = HIL_COMMAND_RESET;
    if (FLIGHT_CONTROLLER_HandleHilPacket(&controller, &packet, 1271000U,
                                           1000U, &errorCode) ||
        (errorCode == NULL))
    {
        s_hilFailureStage = "hil_reset_must_reject_at_150ms";
        return false;
    }
    s_hilFailureStage = "hil_arm_estop_latched";
    packet.sequence = 4U;
    packet.payload[0] = HIL_COMMAND_ARM;
    if (FLIGHT_CONTROLLER_HandleHilPacket(&controller, &packet, 1272000U,
                                           1000U, &errorCode) ||
        (errorCode == NULL) ||
        (strcmp(errorCode, "estop_latched") != 0) ||
        FLIGHT_CONTROLLER_IsArmed(&controller))
    {
        return false;
    }
    s_hilFailureStage = "hil_reset";
    packet.sequence = 5U;
    packet.payload[0] = HIL_COMMAND_RESET;
    if (!FLIGHT_CONTROLLER_HandleHilPacket(&controller, &packet, 1120010U,
                                            1000U, &errorCode) ||
        FLIGHT_CONTROLLER_IsArmed(&controller))
    {
        return false;
    }

    s_hilFailureStage = "hil_timeout_rearm_sensor";
    packet.type = HIL_PACKET_VIRTUAL_IMU;
    packet.sequence = 112U;
    packet.timestamp_ms = 1130U;
    packet.payload_length = 28U;
    hil_store_i32(&packet.payload[0], 0);
    hil_store_i32(&packet.payload[4], -1702);
    hil_store_i32(&packet.payload[8], -9658);
    hil_store_i32(&packet.payload[12], 0);
    hil_store_i32(&packet.payload[16], 0);
    hil_store_i32(&packet.payload[20], 0);
    hil_store_i32(&packet.payload[24], 101321);
    if (!FLIGHT_CONTROLLER_HandleHilPacket(&controller, &packet, 1130000U,
                                            1000U, &errorCode))
    {
        return false;
    }
    packet.type = HIL_PACKET_PILOT_SETPOINT;
    packet.sequence = 4U;
    packet.timestamp_ms = 1130U;
    packet.payload_length = 9U;
    hil_store_u16(&packet.payload[0], 0U);
    hil_store_u16(&packet.payload[2], 0U);
    hil_store_u16(&packet.payload[4], 0U);
    hil_store_u16(&packet.payload[6], 0U);
    packet.payload[8] = 0U;
    if (!FLIGHT_CONTROLLER_HandleHilPacket(&controller, &packet, 1130001U,
                                            1000U, &errorCode))
    {
        return false;
    }
    packet.type = HIL_PACKET_COMMAND;
    packet.sequence = 6U;
    packet.timestamp_ms = 1130U;
    packet.payload_length = 1U;
    packet.payload[0] = HIL_COMMAND_ARM;
    if (!FLIGHT_CONTROLLER_HandleHilPacket(&controller, &packet, 1130002U,
            1000U, &errorCode) || !FLIGHT_CONTROLLER_IsArmed(&controller))
    {
        return false;
    }
    (void)memset(&packet, 0, sizeof(packet));
    packet.type = HIL_PACKET_PILOT_SETPOINT;
    packet.sequence = 5U;
    packet.timestamp_ms = 1131U;
    packet.payload_length = 9U;
    hil_store_u16(&packet.payload[6], 500U);
    if (!FLIGHT_CONTROLLER_HandleHilPacket(&controller, &packet, 1130003U,
                                            1000U, &errorCode))
    {
        return false;
    }
    (void)memset(&packet, 0, sizeof(packet));
    packet.type = HIL_PACKET_VIRTUAL_IMU;
    packet.sequence = 113U;
    packet.timestamp_ms = 1140U;
    packet.payload_length = 28U;
    hil_store_i32(&packet.payload[0], 0);
    hil_store_i32(&packet.payload[4], 0);
    hil_store_i32(&packet.payload[8], -9807);
    hil_store_i32(&packet.payload[12], 0);
    hil_store_i32(&packet.payload[16], 0);
    hil_store_i32(&packet.payload[20], 0);
    hil_store_i32(&packet.payload[24], 101325);
    if (!FLIGHT_CONTROLLER_HandleHilPacket(&controller, &packet, 1140000U,
            1000U, &errorCode) || !FLIGHT_CONTROLLER_IsArmed(&controller) ||
        (controller.motors.m1 == 0U && controller.motors.m2 == 0U &&
         controller.motors.m3 == 0U && controller.motors.m4 == 0U))
    {
        s_hilFailureStage = "hil_timeout_armed_nonzero_entry";
        return false;
    }

    s_hilFailureStage = "hil_timeout";
    FLIGHT_CONTROLLER_Tick(&controller, 1291001U, 1000U);
    return !FLIGHT_CONTROLLER_IsArmed(&controller) &&
           (controller.signalStatus == FLIGHT_SIGNAL_STALE) &&
           (controller.motors.m1 == 0U) && (controller.motors.m2 == 0U) &&
           (controller.motors.m3 == 0U) && (controller.motors.m4 == 0U);
}

static bool hil_invalid_sensor_recovery_test(void)
{
    const char *errorCode = NULL;
    uint32_t index;

    s_hilFailureStage = "hil_recovery_sync";
    hil_test_reset();
    packet.type = HIL_PACKET_SYNC;
    if (!FLIGHT_CONTROLLER_HandleHilPacket(&controller, &packet, 0U, 1000U,
                                            &errorCode))
    {
        return false;
    }

    packet.type = HIL_PACKET_VIRTUAL_IMU;
    packet.payload_length = 28U;
    hil_store_i32(&packet.payload[0], 0);
    hil_store_i32(&packet.payload[4], 0);
    hil_store_i32(&packet.payload[8], -9807);
    hil_store_i32(&packet.payload[12], 0);
    hil_store_i32(&packet.payload[16], 0);
    hil_store_i32(&packet.payload[20], 0);
    hil_store_i32(&packet.payload[24], 101325);
    for (index = 0U; index < 10U; index++)
    {
        packet.sequence = (uint16_t)index;
        packet.timestamp_ms = (index + 1U) * 10U;
        if (!FLIGHT_CONTROLLER_HandleHilPacket(&controller, &packet,
                (index + 1U) * 10000U, 1000U, &errorCode))
        {
            return false;
        }
    }
    if (!FLIGHT_CONTROLLER_IsCalibrated(&controller) || !controller.dataValid)
    {
        return false;
    }

    s_hilFailureStage = "hil_recovery_invalid_sensor";
    packet.sequence = 10U;
    packet.timestamp_ms = 110U;
    hil_store_i32(&packet.payload[8], -50000);
    if (FLIGHT_CONTROLLER_HandleHilPacket(&controller, &packet, 110000U,
                                           1000U, &errorCode) ||
        (errorCode == NULL) || (strcmp(errorCode, "sensor_invalid") != 0) ||
        controller.dataValid || FLIGHT_CONTROLLER_IsArmed(&controller) ||
        (controller.lastTimestampMs != 110U))
    {
        return false;
    }

    s_hilFailureStage = "hil_recovery_after_invalid_sensor";
    packet.sequence = 11U;
    packet.timestamp_ms = 120U;
    hil_store_i32(&packet.payload[8], -9807);
    if (!FLIGHT_CONTROLLER_HandleHilPacket(&controller, &packet, 120000U,
                                            1000U, &errorCode) ||
        !controller.dataValid || !FLIGHT_CONTROLLER_IsCalibrated(&controller))
    {
        return false;
    }

    s_hilFailureStage = "hil_recovery_timestamp_discontinuity";
    packet.sequence = 12U;
    packet.timestamp_ms = 1121U;
    if (FLIGHT_CONTROLLER_HandleHilPacket(&controller, &packet, 1121000U,
                                           1000U, &errorCode) ||
        (errorCode == NULL) || (strcmp(errorCode, "sensor_timestamp") != 0) ||
        controller.dataValid || FLIGHT_CONTROLLER_IsArmed(&controller) ||
        (controller.lastTimestampMs != 1121U))
    {
        return false;
    }

    s_hilFailureStage = "hil_recovery_after_timestamp_discontinuity";
    packet.sequence = 13U;
    packet.timestamp_ms = 1131U;
    return FLIGHT_CONTROLLER_HandleHilPacket(&controller, &packet, 1131000U,
                                              1000U, &errorCode) &&
           controller.dataValid && FLIGHT_CONTROLLER_IsCalibrated(&controller);
}

static bool hil_low_specific_force_test(void)
{
    const char *errorCode = NULL;
    uint32_t index;

    s_hilFailureStage = "hil_low_g_sync";
    hil_test_reset();
    packet.type = HIL_PACKET_SYNC;
    if (!FLIGHT_CONTROLLER_HandleHilPacket(&controller, &packet, 0U, 1000U,
                                            &errorCode))
    {
        return false;
    }

    s_hilFailureStage = "hil_low_g_calibration";
    packet.type = HIL_PACKET_VIRTUAL_IMU;
    packet.payload_length = 28U;
    hil_store_i32(&packet.payload[0], 0);
    hil_store_i32(&packet.payload[4], 0);
    hil_store_i32(&packet.payload[8], -9807);
    hil_store_i32(&packet.payload[12], 0);
    hil_store_i32(&packet.payload[16], 0);
    hil_store_i32(&packet.payload[20], 0);
    hil_store_i32(&packet.payload[24], 101325);
    for (index = 0U; index < 10U; index++)
    {
        packet.sequence = (uint16_t)index;
        packet.timestamp_ms = (index + 1U) * 10U;
        if (!FLIGHT_CONTROLLER_HandleHilPacket(&controller, &packet,
                (index + 1U) * 10000U, 1000U, &errorCode))
        {
            return false;
        }
    }
    if (!FLIGHT_CONTROLLER_IsCalibrated(&controller))
    {
        return false;
    }

    s_hilFailureStage = "hil_low_g_pilot";
    packet.type = HIL_PACKET_PILOT_SETPOINT;
    packet.sequence = 0U;
    packet.timestamp_ms = 100U;
    packet.payload_length = 9U;
    hil_store_u16(&packet.payload[0], 0U);
    hil_store_u16(&packet.payload[2], 0U);
    hil_store_u16(&packet.payload[4], 0U);
    hil_store_u16(&packet.payload[6], 0U);
    packet.payload[8] = 0U;
    if (!FLIGHT_CONTROLLER_HandleHilPacket(&controller, &packet, 100000U,
                                            1000U, &errorCode))
    {
        return false;
    }

    s_hilFailureStage = "hil_low_g_arm";
    packet.type = HIL_PACKET_COMMAND;
    packet.sequence = 1U;
    packet.payload_length = 1U;
    packet.payload[0] = HIL_COMMAND_ARM;
    if (!FLIGHT_CONTROLLER_HandleHilPacket(&controller, &packet, 100001U,
                                            1000U, &errorCode) ||
        !FLIGHT_CONTROLLER_IsArmed(&controller))
    {
        return false;
    }

    s_hilFailureStage = "hil_low_g_post_arm_throttle";
    (void)memset(&packet, 0, sizeof(packet));
    packet.type = HIL_PACKET_PILOT_SETPOINT;
    packet.sequence = 2U;
    packet.timestamp_ms = 101U;
    packet.payload_length = 9U;
    hil_store_u16(&packet.payload[6], 500U);
    if (!FLIGHT_CONTROLLER_HandleHilPacket(&controller, &packet, 100002U,
                                            1000U, &errorCode))
    {
        return false;
    }

    s_hilFailureStage = "hil_low_specific_force";
    packet.type = HIL_PACKET_VIRTUAL_IMU;
    packet.sequence = 10U;
    packet.timestamp_ms = 110U;
    packet.payload_length = 28U;
    hil_store_i32(&packet.payload[0], -250);
    hil_store_i32(&packet.payload[4], 0);
    hil_store_i32(&packet.payload[8], 0);
    hil_store_i32(&packet.payload[12], 0);
    hil_store_i32(&packet.payload[16], 0);
    hil_store_i32(&packet.payload[20], 0);
    hil_store_i32(&packet.payload[24], 101325);
    if (!FLIGHT_CONTROLLER_HandleHilPacket(&controller, &packet, 110000U,
                                            1000U, &errorCode) ||
        !controller.dataValid || !FLIGHT_CONTROLLER_IsArmed(&controller) ||
        !FLIGHT_CONTROLLER_IsCalibrated(&controller) ||
        (controller.hilFailsafeCount != 0U) ||
        (controller.failsafe.reason != FAILSAFE_OK) ||
        (controller.motors.m1 == 0U && controller.motors.m2 == 0U &&
         controller.motors.m3 == 0U && controller.motors.m4 == 0U) ||
        !near(controller.attitude.roll_deg, 0.0f, 0.1f) ||
        !near(controller.attitude.pitch_deg, 0.0f, 0.1f))
    {
        return false;
    }

    s_hilFailureStage = "hil_low_g_recovery";
    packet.sequence = 11U;
    packet.timestamp_ms = 120U;
    hil_store_i32(&packet.payload[0], 0);
    hil_store_i32(&packet.payload[4], 0);
    hil_store_i32(&packet.payload[8], -9807);
    return FLIGHT_CONTROLLER_HandleHilPacket(&controller, &packet, 120000U,
                                              1000U, &errorCode) &&
           FLIGHT_CONTROLLER_IsArmed(&controller) &&
           (controller.hilFailsafeCount == 0U);
}

static bool hil_firmware_regression_test(void)
{
    const char *errorCode = NULL;
    uint32_t index;
    float barometerReference;
    imu_processor_t wrapProcessor;
    protocol_message_t sample;
    attitude_t wrappedAttitude;
    pid_controller_t derivativePid;
    pid_controller_t pOnlyPid;
    mixer_input_t mixerInput;
    motor_outputs_t motors;
    char signedFloatLine[] = "IMU,1,1, -1,0,9.80665,0,0,0";
    char hexFloatLine[] = "IMU,1,1,0x1p0,0,9.80665,0,0,0";
    protocol_message_t parsedMessage;

    s_hilFailureStage = "hil_regression_sync";
    hil_test_reset();
    packet.type = HIL_PACKET_SYNC;
    if (!FLIGHT_CONTROLLER_HandleHilPacket(&controller, &packet, 0U, 1000U,
                                            &errorCode))
    {
        return false;
    }

    s_hilFailureStage = "hil_regression_calibration";
    packet.type = HIL_PACKET_VIRTUAL_IMU;
    packet.payload_length = 28U;
    hil_store_i32(&packet.payload[0], 0);
    hil_store_i32(&packet.payload[4], 0);
    hil_store_i32(&packet.payload[8], -9807);
    hil_store_i32(&packet.payload[12], 0);
    hil_store_i32(&packet.payload[16], 0);
    hil_store_i32(&packet.payload[20], 0);
    hil_store_i32(&packet.payload[24], 101325);
    for (index = 0U; index < 10U; index++)
    {
        packet.sequence = (uint16_t)index;
        packet.timestamp_ms = (index + 1U) * 10U;
        if (!FLIGHT_CONTROLLER_HandleHilPacket(&controller, &packet,
                (index + 1U) * 10000U, 1000U, &errorCode))
        {
            return false;
        }
    }

    s_hilFailureStage = "hil_arm_sensor_freshness_gate";
    packet.type = HIL_PACKET_PILOT_SETPOINT;
    packet.sequence = 0U;
    packet.timestamp_ms = 100U;
    packet.payload_length = 9U;
    hil_store_u16(&packet.payload[6], 0U);
    packet.payload[8] = 0U;
    if (!FLIGHT_CONTROLLER_HandleHilPacket(&controller, &packet, 100001U,
                                            1000U, &errorCode))
    {
        return false;
    }
    packet.type = HIL_PACKET_COMMAND;
    packet.sequence = 0U;
    packet.timestamp_ms = 251U;
    packet.payload_length = 1U;
    packet.payload[0] = HIL_COMMAND_ARM;
    if (FLIGHT_CONTROLLER_HandleHilPacket(&controller, &packet, 251001U,
            1000U, &errorCode) || (errorCode == NULL) ||
        (strcmp(errorCode, "sensor_stale") != 0) ||
        FLIGHT_CONTROLLER_IsArmed(&controller))
    {
        return false;
    }

    s_hilFailureStage = "hil_disarmed_pid_reset";
    (void)memset(&packet, 0, sizeof(packet));
    packet.type = HIL_PACKET_VIRTUAL_IMU;
    packet.payload_length = 28U;
    hil_store_i32(&packet.payload[0], 0);
    hil_store_i32(&packet.payload[4], -3420);
    hil_store_i32(&packet.payload[8], -9208);
    hil_store_i32(&packet.payload[12], 0);
    hil_store_i32(&packet.payload[16], 0);
    hil_store_i32(&packet.payload[20], 0);
    hil_store_i32(&packet.payload[24], 101325);
    for (index = 0U; index < 200U; index++)
    {
        packet.sequence = (uint16_t)(10U + index);
        packet.timestamp_ms = 110U + index * 10U;
        if (!FLIGHT_CONTROLLER_HandleHilPacket(&controller, &packet,
                260000U + index * 10000U, 1000U, &errorCode))
        {
            return false;
        }
    }
    if ((controller.attitudePid[0].integral != 0.0f) ||
        (controller.attitudePid[1].integral != 0.0f) ||
        (controller.ratePid[0].integral != 0.0f) ||
        (controller.ratePid[1].integral != 0.0f) ||
        (controller.ratePid[2].integral != 0.0f) ||
        (controller.motors.m1 != 0U) || (controller.motors.m2 != 0U) ||
        (controller.motors.m3 != 0U) || (controller.motors.m4 != 0U))
    {
        return false;
    }

    s_hilFailureStage = "ascii_rejected_in_hil_mode";
    memset(&parsedMessage, 0, sizeof(parsedMessage));
    parsedMessage.type = PROTOCOL_MESSAGE_COMMAND;
    parsedMessage.command = PROTOCOL_COMMAND_ARM;
    if (FLIGHT_CONTROLLER_HandleMessage(&controller, &parsedMessage,
            2250000U, &errorCode) || (errorCode == NULL) ||
        (strcmp(errorCode, "hil_mode_active") != 0))
    {
        return false;
    }

    s_hilFailureStage = "hil_arm_resets_pid_and_signal";
    packet.type = HIL_PACKET_PILOT_SETPOINT;
    packet.sequence = 1U;
    packet.timestamp_ms = 2101U;
    packet.payload_length = 9U;
    hil_store_u16(&packet.payload[0],
        (uint16_t)(int16_t)lroundf(controller.attitude.roll_deg * 100.0f));
    hil_store_u16(&packet.payload[2], 0U);
    hil_store_u16(&packet.payload[4], 0U);
    hil_store_u16(&packet.payload[6], 50U);
    packet.payload[8] = 0U;
    if (!FLIGHT_CONTROLLER_HandleHilPacket(&controller, &packet, 2250001U,
                                            1000U, &errorCode))
    {
        return false;
    }
    packet.type = HIL_PACKET_COMMAND;
    packet.sequence = 0U;
    packet.timestamp_ms = 2101U;
    packet.payload_length = 1U;
    packet.payload[0] = HIL_COMMAND_ARM;
    if (!FLIGHT_CONTROLLER_HandleHilPacket(&controller, &packet, 2250002U,
            1000U, &errorCode) || !FLIGHT_CONTROLLER_IsArmed(&controller) ||
        (controller.signalStatus != FLIGHT_SIGNAL_OK) ||
        (controller.attitudePid[0].integral != 0.0f) ||
        (controller.attitudePid[1].integral != 0.0f) ||
        (controller.ratePid[0].integral != 0.0f) ||
        (controller.ratePid[1].integral != 0.0f) ||
        (controller.ratePid[2].integral != 0.0f))
    {
        return false;
    }
    (void)memset(&packet, 0, sizeof(packet));
    packet.type = HIL_PACKET_VIRTUAL_IMU;
    packet.sequence = 210U;
    packet.timestamp_ms = 2110U;
    packet.payload_length = 28U;
    hil_store_i32(&packet.payload[0], 0);
    hil_store_i32(&packet.payload[4], -3420);
    hil_store_i32(&packet.payload[8], -9208);
    hil_store_i32(&packet.payload[12], 0);
    hil_store_i32(&packet.payload[16], 0);
    hil_store_i32(&packet.payload[20], 0);
    hil_store_i32(&packet.payload[24], 101325);
    if (!FLIGHT_CONTROLLER_HandleHilPacket(&controller, &packet, 2260000U,
            1000U, &errorCode) ||
        (controller.motors.m1 != controller.motors.m2) ||
        (controller.motors.m1 != controller.motors.m3) ||
        (controller.motors.m1 != controller.motors.m4) ||
        (controller.motors.m1 == 0U))
    {
        return false;
    }

    s_hilFailureStage = "hil_unknown_packet_type";
    packet.type = 0x7FU;
    packet.payload_length = 0U;
    if (FLIGHT_CONTROLLER_HandleHilPacket(&controller, &packet, 2260001U,
            1000U, &errorCode) || (errorCode == NULL) ||
        (strcmp(errorCode, "hil_type") != 0))
    {
        return false;
    }

    s_hilFailureStage = "hil_gyro_range";
    packet.type = HIL_PACKET_VIRTUAL_IMU;
    packet.sequence = 211U;
    packet.timestamp_ms = 2120U;
    packet.payload_length = 28U;
    hil_store_i32(&packet.payload[12], 3600000);
    if (FLIGHT_CONTROLLER_HandleHilPacket(&controller, &packet, 2260002U,
            1000U, &errorCode) || (errorCode == NULL) ||
        (strcmp(errorCode, "sensor_range") != 0))
    {
        return false;
    }

    s_hilFailureStage = "hil_invalid_sample_does_not_change_barometer";
    barometerReference = controller.barometerReferencePa;
    packet.sequence = 212U;
    packet.timestamp_ms = 2130U;
    hil_store_i32(&packet.payload[0], -41000);
    hil_store_i32(&packet.payload[12], 0);
    if (FLIGHT_CONTROLLER_HandleHilPacket(&controller, &packet, 2260003U,
            1000U, &errorCode) || (errorCode == NULL) ||
        (strcmp(errorCode, "sensor_invalid") != 0) ||
        !near(controller.barometerReferencePa, barometerReference, 0.001f) ||
        (controller.lastTimestampMs != 2130U))
    {
        return false;
    }

    s_hilFailureStage = "hil_backward_timestamp_preserves_state";
    packet.sequence = 213U;
    packet.timestamp_ms = 2129U;
    hil_store_i32(&packet.payload[0], 0);
    hil_store_i32(&packet.payload[24], 90000);
    if (FLIGHT_CONTROLLER_HandleHilPacket(&controller, &packet, 2260004U,
            1000U, &errorCode) || (errorCode == NULL) ||
        (strcmp(errorCode, "sensor_timestamp") != 0) ||
        (controller.lastTimestampMs != 2130U) ||
        !near(controller.barometerReferencePa, barometerReference, 0.001f))
    {
        return false;
    }

    s_hilFailureStage = "hil_disarmed_pilot_expiry_wrap";
    controller.dataValid = true;
    controller.lastReceiveCycles = 0xFFFFF000U;
    controller.pilotValid = true;
    controller.haveHilPilotSequence = true;
    controller.lastHilPilotCycles = 0xFFFFF000U;
    FLIGHT_CONTROLLER_Tick(&controller, 0x00002000U, 40U);
    if (controller.pilotValid)
    {
        return false;
    }
    controller.dataValid = true;
    controller.lastReceiveCycles = 0x00002000U;
    packet.type = HIL_PACKET_COMMAND;
    packet.sequence = 1U;
    packet.payload_length = 1U;
    packet.payload[0] = HIL_COMMAND_ARM;
    if (FLIGHT_CONTROLLER_HandleHilPacket(&controller, &packet, 0x00002000U,
            40U, &errorCode) || (errorCode == NULL) ||
        (strcmp(errorCode, "sensor_stale") != 0) ||
        FLIGHT_CONTROLLER_IsArmed(&controller))
    {
        return false;
    }

    s_hilFailureStage = "estop_reason_preserved_on_timeout";
    FAILSAFE_Disarm(&controller.failsafe, FAILSAFE_EMERGENCY_STOP, true);
    controller.dataValid = true;
    controller.lastReceiveCycles = 0U;
    FLIGHT_CONTROLLER_Tick(&controller, 200000U, 1000U);
    if (controller.failsafe.reason != FAILSAFE_EMERGENCY_STOP)
    {
        return false;
    }

    s_hilFailureStage = "imu_shortest_angle_blend";
    IMU_ProcessorInit(&wrapProcessor, 0.5f);
    wrapProcessor.calibrated = true;
    wrapProcessor.attitude_initialized = true;
    wrapProcessor.roll_deg = 179.5f;
    wrapProcessor.neutral_roll_deg = -179.5f;
    memset(&sample, 0, sizeof(sample));
    sample.ay = -0.0856f;
    sample.az = -9.8063f;
    if (IMU_ProcessSample(&wrapProcessor, &sample, 0.01f) != IMU_UPDATE_READY)
    {
        return false;
    }
    IMU_GetAttitude(&wrapProcessor, &wrappedAttitude);
    if ((fabsf(wrapProcessor.roll_deg) < 179.0f) ||
        (fabsf(wrappedAttitude.roll_deg) > 2.0f))
    {
        return false;
    }

    s_hilFailureStage = "pid_setpoint_derivative_and_zero_ki";
    PID_Init(&derivativePid, 0.0f, 0.0f, 1.0f, -10.0f, 10.0f);
    if (!near(PID_Update(&derivativePid, 0.0f, 1.0f, 0.01f), 0.0f, 0.001f) ||
        !near(PID_Update(&derivativePid, 10.0f, 1.0f, 0.01f), 0.0f, 0.001f))
    {
        return false;
    }
    PID_Init(&pOnlyPid, 1.0f, 0.0f, 0.0f, -10.0f, 10.0f);
    for (index = 0U; index < 1000U; index++)
    {
        (void)PID_Update(&pOnlyPid, 10.0f, 0.0f, 0.01f);
    }
    if (pOnlyPid.integral != 0.0f)
    {
        return false;
    }

    s_hilFailureStage = "motor_high_throttle_desaturation";
    mixerInput.throttle = 1.0f;
    mixerInput.roll = 1.0f;
    mixerInput.pitch = 0.0f;
    mixerInput.yaw = 0.0f;
    if (!MOTOR_MixQuadX(&mixerInput, true, &motors) ||
        (motors.m1 != 1000U) || (motors.m2 != 500U) ||
        (motors.m3 != 500U) || (motors.m4 != 1000U))
    {
        return false;
    }

    s_hilFailureStage = "protocol_reject_whitespace_float";
    if (PROTOCOL_Parse(signedFloatLine, &parsedMessage, &errorCode))
    {
        return false;
    }
    s_hilFailureStage = "protocol_reject_hex_float";
    if (PROTOCOL_Parse(hexFloatLine, &parsedMessage, &errorCode))
    {
        return false;
    }
    return true;
}

static bool hil_pilot_timeout_test(void)
{
    const char *errorCode = NULL;
    uint32_t index;

    s_hilFailureStage = "hil_pilot_timeout_sync";
    hil_test_reset();
    packet.type = HIL_PACKET_SYNC;
    if (!FLIGHT_CONTROLLER_HandleHilPacket(&controller, &packet, 0U, 1000U,
                                            &errorCode))
    {
        return false;
    }
    packet.type = HIL_PACKET_VIRTUAL_IMU;
    packet.payload_length = 28U;
    hil_store_i32(&packet.payload[0], 0);
    hil_store_i32(&packet.payload[4], 0);
    hil_store_i32(&packet.payload[8], -9807);
    hil_store_i32(&packet.payload[12], 0);
    hil_store_i32(&packet.payload[16], 0);
    hil_store_i32(&packet.payload[20], 0);
    hil_store_i32(&packet.payload[24], 101325);
    for (index = 0U; index < 10U; index++)
    {
        packet.sequence = (uint16_t)index;
        packet.timestamp_ms = (index + 1U) * 10U;
        if (!FLIGHT_CONTROLLER_HandleHilPacket(&controller, &packet,
                (index + 1U) * 10000U, 1000U, &errorCode))
        {
            return false;
        }
    }

    s_hilFailureStage = "hil_pilot_timeout_arm";
    packet.type = HIL_PACKET_PILOT_SETPOINT;
    packet.sequence = 0U;
    packet.timestamp_ms = 100U;
    packet.payload_length = 9U;
    hil_store_u16(&packet.payload[6], 0U);
    packet.payload[8] = 0U;
    if (!FLIGHT_CONTROLLER_HandleHilPacket(&controller, &packet, 100001U,
                                            1000U, &errorCode))
    {
        return false;
    }
    packet.type = HIL_PACKET_COMMAND;
    packet.sequence = 0U;
    packet.payload_length = 1U;
    packet.payload[0] = HIL_COMMAND_ARM;
    if (!FLIGHT_CONTROLLER_HandleHilPacket(&controller, &packet, 100002U,
            1000U, &errorCode) || !FLIGHT_CONTROLLER_IsArmed(&controller))
    {
        return false;
    }
    packet.type = HIL_PACKET_PILOT_SETPOINT;
    packet.sequence = 1U;
    packet.timestamp_ms = 101U;
    packet.payload_length = 9U;
    hil_store_u16(&packet.payload[6], 500U);
    if (!FLIGHT_CONTROLLER_HandleHilPacket(&controller, &packet, 100003U,
                                            1000U, &errorCode))
    {
        return false;
    }

    s_hilFailureStage = "hil_pilot_timeout_sensor_refresh";
    (void)memset(&packet, 0, sizeof(packet));
    packet.type = HIL_PACKET_VIRTUAL_IMU;
    packet.payload_length = 28U;
    hil_store_i32(&packet.payload[0], 0);
    hil_store_i32(&packet.payload[4], 0);
    hil_store_i32(&packet.payload[8], -9807);
    hil_store_i32(&packet.payload[12], 0);
    hil_store_i32(&packet.payload[16], 0);
    hil_store_i32(&packet.payload[20], 0);
    hil_store_i32(&packet.payload[24], 101325);
    for (index = 0U; index < 3U; index++)
    {
        packet.sequence = (uint16_t)(10U + index);
        packet.timestamp_ms = 110U + (index + 1U) * 100U;
        if (!FLIGHT_CONTROLLER_HandleHilPacket(&controller, &packet,
                110000U + (index + 1U) * 100000U, 1000U, &errorCode))
        {
            return false;
        }
    }
    if (!FLIGHT_CONTROLLER_IsArmed(&controller) ||
        (controller.motors.m1 == 0U && controller.motors.m2 == 0U &&
         controller.motors.m3 == 0U && controller.motors.m4 == 0U))
    {
        return false;
    }

    s_hilFailureStage = "hil_pilot_timeout_disarms";
    FLIGHT_CONTROLLER_Tick(&controller, 410001U, 1000U);
    return !FLIGHT_CONTROLLER_IsArmed(&controller) &&
           !controller.pilotValid &&
           (controller.motors.m1 == 0U) && (controller.motors.m2 == 0U) &&
           (controller.motors.m3 == 0U) && (controller.motors.m4 == 0U);
}

bool SELF_TEST_Run(void)
{
    char validLine[] = "IMU,7,1000,0,0,9.80665,0,0,0";
    char invalidLine[] = "IMU,7,1000,nan,0,9.80665,0,0,0";
    char signedSequenceLine[] = "IMU, -1,1000,0,0,9.80665,0,0,0";
    char configLine[] = "CONFIG,3,1,25,0.5";
    char commandLine[] = "COMMAND,THROTTLE,0.5";
    char syncLine[] = "COMMAND,SYNC";
    protocol_message_t message;
    const char *errorCode;
    mixer_input_t mixerInput;
    motor_outputs_t motors;
    pid_controller_t pid;
    failsafe_state_t failsafe;
    imu_processor_t imu;
    pilot_mapper_t mapper;
    pilot_setpoint_t setpoint;
    attitude_t attitude;
    uint32_t index;
    static const uint8_t crcVector[] = "123456789";
    uint32_t hilFrameLength;

    s_failureReason = "self_test";
    s_failureReason = "protocol_valid_imu";
    if (!PROTOCOL_Parse(validLine, &message, &errorCode) ||
        (message.type != PROTOCOL_MESSAGE_IMU) ||
        (message.sequence != 7U) || !near(message.az, 9.80665f, 0.0001f))
    {
        return false;
    }

    s_failureReason = "protocol_reject_nonfinite_imu";
    if (PROTOCOL_Parse(invalidLine, &message, &errorCode))
    {
        return false;
    }
    s_failureReason = "protocol_reject_signed_sequence";
    if (PROTOCOL_Parse(signedSequenceLine, &message, &errorCode))
    {
        return false;
    }
    s_failureReason = "protocol_config";
    if (!PROTOCOL_Parse(configLine, &message, &errorCode) ||
        (message.type != PROTOCOL_MESSAGE_CONFIG) ||
        !near(message.max_angle_deg, 25.0f, 0.0001f))
    {
        return false;
    }
    s_failureReason = "protocol_throttle_command";
    if (!PROTOCOL_Parse(commandLine, &message, &errorCode) ||
        (message.command != PROTOCOL_COMMAND_SET_THROTTLE) ||
        !near(message.value, 0.5f, 0.0001f))
    {
        return false;
    }
    s_failureReason = "protocol_sync_command";
    if (!PROTOCOL_Parse(syncLine, &message, &errorCode) ||
        (message.command != PROTOCOL_COMMAND_SYNC))
    {
        return false;
    }
    s_hilFailureStage = "hil_sensor_axis_mapping";
    if (!hil_sensor_axis_mapping_test())
    {
        s_failureReason = s_hilFailureStage;
        return false;
    }
    s_hilFailureStage = "hil_arm_sync_gate";
    if (!hil_arm_sync_gate_test())
    {
        s_failureReason = s_hilFailureStage;
        return false;
    }
    (void)memset(&packet, 0, sizeof(packet));
    (void)memset(&decoded, 0, sizeof(decoded));
    (void)memset(corruptFrame, 0, sizeof(corruptFrame));
    packet.type = HIL_PACKET_SYNC;
    packet.sequence = 65535U;
    packet.timestamp_ms = 123456U;
    if ((HIL_Crc16(crcVector, 9U) != 0x29B1U) ||
        !HIL_Encode(&packet, corruptFrame, sizeof(corruptFrame), &hilFrameLength) ||
        !HIL_Decode(corruptFrame, hilFrameLength, &decoded) ||
        (decoded.type != HIL_PACKET_SYNC) ||
        (decoded.sequence != 65535U) ||
        (decoded.timestamp_ms != 123456U))
    {
        return false;
    }
    if (!hil_control_test())
    {
        s_failureReason = s_hilFailureStage;
        return false;
    }
    if (!hil_low_specific_force_test())
    {
        s_failureReason = s_hilFailureStage;
        return false;
    }
    if (!hil_invalid_sensor_recovery_test())
    {
        s_failureReason = s_hilFailureStage;
        return false;
    }
    if (!hil_firmware_regression_test())
    {
        s_failureReason = s_hilFailureStage;
        return false;
    }
    if (!hil_pilot_timeout_test())
    {
        s_failureReason = s_hilFailureStage;
        return false;
    }

    s_failureReason = "motor_disarmed_zero";
    if (!MOTOR_MixQuadX(NULL, false, &motors) ||
        (motors.m1 != 0U) || (motors.m2 != 0U) ||
        (motors.m3 != 0U) || (motors.m4 != 0U))
    {
        return false;
    }

    mixerInput.throttle = 0.5f;
    mixerInput.roll = 0.0f;
    mixerInput.pitch = 0.0f;
    mixerInput.yaw = 0.0f;
    s_failureReason = "motor_collective";
    if (!MOTOR_MixQuadX(&mixerInput, true, &motors) ||
        (motors.m1 != 500U) || (motors.m2 != 500U) ||
        (motors.m3 != 500U) || (motors.m4 != 500U))
    {
        return false;
    }

    mixerInput.roll = 1.0f;
    s_failureReason = "motor_roll_mix";
    if (!MOTOR_MixQuadX(&mixerInput, true, &motors) ||
        (motors.m1 != 750U) || (motors.m2 != 250U) ||
        (motors.m3 != 250U) || (motors.m4 != 750U))
    {
        return false;
    }

    mixerInput.roll = 0.0f;
    mixerInput.pitch = 1.0f;
    s_failureReason = "motor_pitch_mix";
    if (!MOTOR_MixQuadX(&mixerInput, true, &motors) ||
        (motors.m1 != 750U) || (motors.m2 != 750U) ||
        (motors.m3 != 250U) || (motors.m4 != 250U))
    {
        return false;
    }

    mixerInput.pitch = 0.0f;
    mixerInput.throttle = 0.5f;
    mixerInput.yaw = 1.0f;
    s_failureReason = "motor_yaw_mix";
    if (!MOTOR_MixQuadX(&mixerInput, true, &motors) ||
        (motors.m1 != 750U) || (motors.m2 != 250U) ||
        (motors.m3 != 750U) || (motors.m4 != 250U))
    {
        return false;
    }

    mixerInput.yaw = 0.0f;
    mixerInput.throttle = 1.0f;
    mixerInput.roll = 1.0f;
    s_failureReason = "motor_high_throttle_desaturation";
    if (!MOTOR_MixQuadX(&mixerInput, true, &motors) ||
        (motors.m1 != 1000U) || (motors.m2 != 500U) ||
        (motors.m3 != 500U) || (motors.m4 != 1000U))
    {
        return false;
    }

    mixerInput.roll = 1.1f;
    s_failureReason = "motor_reject_out_of_range";
    if (MOTOR_MixQuadX(&mixerInput, true, &motors) ||
        (motors.m1 != 0U) || (motors.m2 != 0U) ||
        (motors.m3 != 0U) || (motors.m4 != 0U))
    {
        return false;
    }

    s_failureReason = "pid_output_limits";
    PID_Init(&pid, 1.0f, 0.0f, 0.0f, -10.0f, 10.0f);
    if (!near(PID_Update(&pid, 20.0f, 0.0f, 0.01f), 10.0f, 0.001f) ||
        !near(PID_Update(&pid, -20.0f, 0.0f, 0.01f), -10.0f, 0.001f))
    {
        return false;
    }

    s_failureReason = "failsafe_arm_gates";
    FAILSAFE_Init(&failsafe);
    if (FAILSAFE_TryArm(&failsafe, false, true) ||
        FAILSAFE_TryArm(&failsafe, true, false) ||
        !FAILSAFE_TryArm(&failsafe, true, true))
    {
        return false;
    }
    FAILSAFE_Disarm(&failsafe, FAILSAFE_EMERGENCY_STOP, true);
    if (FAILSAFE_TryArm(&failsafe, true, true))
    {
        return false;
    }

    s_failureReason = "ascii_arm_requires_calibration";
    FLIGHT_CONTROLLER_Init(&controller);
    memset(&message, 0, sizeof(message));
    message.type = PROTOCOL_MESSAGE_COMMAND;
    message.command = PROTOCOL_COMMAND_ARM;
    errorCode = NULL;
    if (FLIGHT_CONTROLLER_HandleMessage(&controller, &message, 0U, &errorCode) ||
        (errorCode == NULL) || (strcmp(errorCode, "calibration_required") != 0))
    {
        return false;
    }
    s_failureReason = "ascii_estop_command";
    message.command = PROTOCOL_COMMAND_ESTOP;
    if (!FLIGHT_CONTROLLER_HandleMessage(&controller, &message, 0U, &errorCode))
    {
        return false;
    }
    s_failureReason = "ascii_arm_blocked_by_estop";
    message.command = PROTOCOL_COMMAND_ARM;
    if (FLIGHT_CONTROLLER_HandleMessage(&controller, &message, 0U, &errorCode) ||
        (errorCode == NULL) || (strcmp(errorCode, "estop_latched") != 0))
    {
        return false;
    }

    s_failureReason = "imu_calibration";
    IMU_ProcessorInit(&imu, 0.5f);
    memset(&message, 0, sizeof(message));
    message.ax = 0.0f;
    message.ay = 0.0f;
    message.az = 9.80665f;
    message.gx = 0.01f;
    message.gy = -0.02f;
    message.gz = 0.005f;
    for (index = 0U; index < 5U; index++)
    {
        (void)IMU_ProcessSample(&imu, &message, 0.2f);
    }
    message.gx = 0.2f;
    (void)IMU_ProcessSample(&imu, &message, 0.2f);
    if ((imu.calibration_count != 0U) || (imu.calibration_restarts != 1U))
    {
        return false;
    }
    message.gx = 0.01f;
    for (index = 0U; index < 10U; index++)
    {
        (void)IMU_ProcessSample(&imu, &message, 0.2f);
    }
    if (!imu.calibrated || !near(imu.gyro_bias_x, 0.01f, 0.0001f) ||
        !near(imu.gyro_bias_y, -0.02f, 0.0001f))
    {
        return false;
    }
    s_failureReason = "pilot_mapper_signs";
    IMU_GetAttitude(&imu, &attitude);
    PILOT_MAPPER_Init(&mapper);
    PILOT_MAPPER_Recenter(&mapper, &attitude);
    attitude.roll_deg = 12.0f;
    attitude.pitch_deg = -12.0f;
    attitude.yaw_deg = 12.0f;
    PILOT_MAPPER_Update(&mapper, &attitude, 0.3f, 0.2f, &setpoint);
    if (!(setpoint.roll_deg > 0.0f) || !(setpoint.pitch_deg < 0.0f) ||
        !(setpoint.yaw_deg > 0.0f) || !near(setpoint.throttle, 0.3f, 0.0001f))
    {
        return false;
    }

    return true;
}
