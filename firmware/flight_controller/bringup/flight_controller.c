#include "flight_controller.h"

#include <math.h>
#include <string.h>

#include "actuator_hal.h"
#include "hil_protocol.h"
#include "sensor_hal.h"
#include "system_time.h"

#define HIL_SENSOR_TIMEOUT_MS 150U
#define HIL_PILOT_TIMEOUT_MS 300U
#define HIL_BAROMETER_SCALE_HEIGHT_M 8434.5f
#define HIL_HOVER_THROTTLE 0.395f
#define HIL_ALTITUDE_PROPORTIONAL_GAIN 0.045f
#define HIL_ALTITUDE_DERIVATIVE_GAIN 0.050f
#define HIL_ALTITUDE_THROTTLE_MAX 0.70f
#define HIL_LOW_THROTTLE_ARM_MAX 0.05f
#define HIL_CONTROL_DEADLINE_MS 15U

static bool sequence_is_newer(uint32_t sequence, uint32_t previous)
{
    uint32_t difference = sequence - previous;
    return (difference != 0U) && (difference < 0x80000000U);
}

static bool hil_sequence_is_newer(uint16_t sequence, uint16_t previous)
{
    uint16_t difference = (uint16_t)(sequence - previous);
    return (difference != 0U) && (difference < 0x8000U);
}

static uint16_t read_u16(const uint8_t *data)
{
    return (uint16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8U));
}

static int16_t read_i16(const uint8_t *data)
{
    return (int16_t)read_u16(data);
}

static void record_hil_sensor_packet(flight_controller_t *controller,
                                     const hil_packet_t *packet,
                                     uint32_t receiveCycles)
{
    controller->lastSequence = packet->sequence;
    controller->lastTimestampMs = packet->timestamp_ms;
    controller->lastReceiveCycles = receiveCycles;
    controller->lastHilSensorSequence = packet->sequence;
    controller->haveHilSensorSequence = true;
    controller->haveTimestamp = true;
}

static bool sensor_is_fresh(const flight_controller_t *controller, uint32_t nowCycles,
                            uint32_t cyclesPerMs)
{
    uint32_t timeoutMs = controller->hilMode ?
                         HIL_SENSOR_TIMEOUT_MS : FLIGHT_SENSOR_TIMEOUT_MS;
    uint32_t timeoutCycles = cyclesPerMs * timeoutMs;
    return controller->dataValid && (cyclesPerMs != 0U) &&
           ((uint32_t)(nowCycles - controller->lastReceiveCycles) <= timeoutCycles);
}

static bool pilot_is_fresh(const flight_controller_t *controller,
                           uint32_t nowCycles, uint32_t cyclesPerMs)
{
    return controller->pilotValid && controller->haveHilPilotSequence &&
           (cyclesPerMs != 0U) &&
           ((uint32_t)(nowCycles - controller->lastHilPilotCycles) <=
            cyclesPerMs * HIL_PILOT_TIMEOUT_MS);
}

static void reset_control_setpoint(flight_controller_t *controller)
{
    controller->throttle = 0.0f;
    controller->hilYawRateRadS = 0.0f;
    controller->altitudeHoldEnabled = false;
    controller->altitudeTargetM = 0.0f;
    memset(&controller->setpoint, 0, sizeof(controller->setpoint));
}

static void disarm(flight_controller_t *controller, failsafe_reason_t reason, bool latch)
{
    bool wasArmed = FAILSAFE_IsArmed(&controller->failsafe);
    motor_outputs_t effective;
    FAILSAFE_Disarm(&controller->failsafe, reason, latch);
    if (controller->hilMode && wasArmed && (reason != FAILSAFE_NOT_ARMED) &&
        (controller->hilFailsafeCount < UINT16_MAX))
    {
        controller->hilFailsafeCount++;
    }
    reset_control_setpoint(controller);
    PID_Reset(&controller->attitudePid[0]);
    PID_Reset(&controller->attitudePid[1]);
    PID_Reset(&controller->ratePid[0]);
    PID_Reset(&controller->ratePid[1]);
    PID_Reset(&controller->ratePid[2]);
    (void)MOTOR_MixQuadX(NULL, false, &controller->motors);
    (void)ACTUATOR_HAL_Apply(
        &controller->motors,
        false,
        controller->failsafe.latched,
        &effective
    );
    controller->motors = effective;
}

static void update_motors(flight_controller_t *controller)
{
    mixer_input_t input;
    motor_outputs_t effective;

    input.throttle = controller->setpoint.throttle;
    input.roll = controller->setpoint.roll_deg / controller->pilot_mapper.max_angle_deg;
    input.pitch = controller->setpoint.pitch_deg / controller->pilot_mapper.max_angle_deg;
    input.yaw = controller->setpoint.yaw_deg / controller->pilot_mapper.max_angle_deg;

    if (!MOTOR_MixQuadX(&input, FAILSAFE_IsArmed(&controller->failsafe),
                        &controller->motors))
    {
        FAILSAFE_Disarm(&controller->failsafe, FAILSAFE_INVALID_INPUT, false);
        (void)MOTOR_MixQuadX(NULL, false, &controller->motors);
    }
    if (!ACTUATOR_HAL_Apply(&controller->motors,
                            FAILSAFE_IsArmed(&controller->failsafe),
                            controller->failsafe.latched, &effective))
    {
        disarm(controller, FAILSAFE_INVALID_INPUT, false);
        (void)MOTOR_MixQuadX(NULL, false, &controller->motors);
        (void)ACTUATOR_HAL_Apply(&controller->motors, false, true, &effective);
    }
    controller->motors = effective;
}

static uint16_t cycles_to_us(uint32_t cycles, uint32_t cyclesPerMs)
{
    uint64_t microseconds;

    if (cyclesPerMs == 0U)
    {
        return 0U;
    }
    microseconds = ((uint64_t)cycles * 1000U) / cyclesPerMs;
    return (microseconds > UINT16_MAX) ? UINT16_MAX : (uint16_t)microseconds;
}

static void update_hil_motors(flight_controller_t *controller, float dtSeconds,
                              const protocol_message_t *sensor,
                              uint32_t cyclesPerMs)
{
    uint32_t controlStartCycles = SYSTEM_TIME_GetCycles();
    motor_outputs_t effective;
    mixer_input_t input;
    float desiredRollRate;
    float desiredPitchRate;
    float measuredRates[3];
    float desiredRates[3];
    float *axes[3] = {&input.roll, &input.pitch, &input.yaw};
    uint32_t index;

    if (controller->haveHilControlStart)
    {
        uint32_t periodCycles =
            controlStartCycles - controller->hilLastControlStartCycles;
        controller->hilControlPeriodUs = cycles_to_us(periodCycles, cyclesPerMs);
        if ((cyclesPerMs != 0U) &&
            (periodCycles > cyclesPerMs * HIL_CONTROL_DEADLINE_MS) &&
            (controller->hilControlDeadlineMisses < UINT16_MAX))
        {
            controller->hilControlDeadlineMisses++;
        }
    }
    controller->hilLastControlStartCycles = controlStartCycles;
    controller->haveHilControlStart = true;

    IMU_GetAttitude(&controller->imu, &controller->attitude);
    if (!FAILSAFE_IsArmed(&controller->failsafe))
    {
        PID_Reset(&controller->attitudePid[0]);
        PID_Reset(&controller->attitudePid[1]);
        PID_Reset(&controller->ratePid[0]);
        PID_Reset(&controller->ratePid[1]);
        PID_Reset(&controller->ratePid[2]);
        (void)MOTOR_MixQuadX(NULL, false, &controller->motors);
        (void)ACTUATOR_HAL_Apply(&controller->motors, false,
                                 controller->failsafe.latched, &effective);
        controller->motors = effective;
        controller->hilControlDurationUs = cycles_to_us(
            SYSTEM_TIME_GetCycles() - controlStartCycles, cyclesPerMs);
        return;
    }

    if (!controller->altitudeHoldEnabled &&
        (controller->throttle <= 0.01f))
    {
        PID_Reset(&controller->attitudePid[0]);
        PID_Reset(&controller->attitudePid[1]);
        PID_Reset(&controller->ratePid[0]);
        PID_Reset(&controller->ratePid[1]);
        PID_Reset(&controller->ratePid[2]);
        (void)MOTOR_MixQuadX(NULL, false, &controller->motors);
        (void)ACTUATOR_HAL_Apply(&controller->motors,
                                 FAILSAFE_IsArmed(&controller->failsafe),
                                 controller->failsafe.latched, &effective);
        controller->motors = effective;
        controller->hilControlDurationUs = cycles_to_us(
            SYSTEM_TIME_GetCycles() - controlStartCycles, cyclesPerMs);
        return;
    }

    desiredRollRate = PID_Update(&controller->attitudePid[0],
                                 controller->setpoint.roll_deg,
                                 controller->attitude.roll_deg, dtSeconds);
    desiredPitchRate = PID_Update(&controller->attitudePid[1],
                                  controller->setpoint.pitch_deg,
                                  controller->attitude.pitch_deg, dtSeconds);
    measuredRates[0] = sensor->gx - controller->imu.gyro_bias_x;
    measuredRates[1] = sensor->gy - controller->imu.gyro_bias_y;
    measuredRates[2] = sensor->gz - controller->imu.gyro_bias_z;
    desiredRates[0] = desiredRollRate;
    desiredRates[1] = desiredPitchRate;
    desiredRates[2] = controller->hilYawRateRadS;

    for (index = 0U; index < 3U; index++)
    {
        *axes[index] = PID_Update(&controller->ratePid[index],
                                  desiredRates[index], measuredRates[index],
                                  dtSeconds);
    }

    if (controller->altitudeHoldEnabled)
    {
        float altitudeError = controller->altitudeTargetM -
                              controller->altitudeEstimateM;
        input.throttle = HIL_HOVER_THROTTLE +
                         HIL_ALTITUDE_PROPORTIONAL_GAIN * altitudeError -
                         HIL_ALTITUDE_DERIVATIVE_GAIN *
                             controller->verticalVelocityEstimateMps;
        if (input.throttle < 0.0f) input.throttle = 0.0f;
        if (input.throttle > HIL_ALTITUDE_THROTTLE_MAX)
            input.throttle = HIL_ALTITUDE_THROTTLE_MAX;
    }
    else
    {
        input.throttle = controller->setpoint.throttle;
    }
    if (!MOTOR_MixQuadX(&input, FAILSAFE_IsArmed(&controller->failsafe),
                        &controller->motors))
    {
        FAILSAFE_Disarm(&controller->failsafe, FAILSAFE_INVALID_INPUT, false);
        reset_control_setpoint(controller);
        (void)MOTOR_MixQuadX(NULL, false, &controller->motors);
    }
    if (!ACTUATOR_HAL_Apply(&controller->motors,
                            FAILSAFE_IsArmed(&controller->failsafe),
                            controller->failsafe.latched, &effective))
    {
        disarm(controller, FAILSAFE_INVALID_INPUT, false);
        (void)MOTOR_MixQuadX(NULL, false, &controller->motors);
        (void)ACTUATOR_HAL_Apply(&controller->motors, false, true, &effective);
    }
    controller->motors = effective;
    controller->hilControlDurationUs = cycles_to_us(
        SYSTEM_TIME_GetCycles() - controlStartCycles, cyclesPerMs
    );
}

void FLIGHT_CONTROLLER_Init(flight_controller_t *controller)
{
    motor_outputs_t effective;

    if (controller == NULL)
    {
        return;
    }

    memset(controller, 0, sizeof(*controller));
    IMU_ProcessorInit(&controller->imu, 0.5f);
    PILOT_MAPPER_Init(&controller->pilot_mapper);
    FAILSAFE_Init(&controller->failsafe);
    PID_Init(&controller->attitudePid[0], 0.06f, 0.0f, 0.0f, -3.0f, 3.0f);
    PID_Init(&controller->attitudePid[1], 0.06f, 0.0f, 0.0f, -3.0f, 3.0f);
    PID_Init(&controller->ratePid[0], 0.12f, 0.0f, 0.006f, -1.0f, 1.0f);
    PID_Init(&controller->ratePid[1], 0.12f, 0.0f, 0.006f, -1.0f, 1.0f);
    PID_Init(&controller->ratePid[2], 1.50f, 0.05f, 0.0f, -1.0f, 1.0f);
    controller->signalStatus = FLIGHT_SIGNAL_WAITING;
    (void)MOTOR_MixQuadX(NULL, false, &controller->motors);
    if (ACTUATOR_HAL_Apply(&controller->motors, false, false, &effective))
    {
        controller->motors = effective;
    }
}

bool FLIGHT_CONTROLLER_HandleMessage(flight_controller_t *controller,
                                     const protocol_message_t *message,
                                     uint32_t receiveCycles,
                                     const char **errorCode)
{
    if ((controller == NULL) || (message == NULL) || (errorCode == NULL))
    {
        return false;
    }

    if (controller->hilMode)
    {
        *errorCode = "hil_mode_active";
        return false;
    }

    *errorCode = "message";
    if (message->type == PROTOCOL_MESSAGE_IMU)
    {
        float dtSeconds = 0.2f;
        imu_update_result_t updateResult;

        if (controller->haveSequence &&
            !sequence_is_newer(message->sequence, controller->lastSequence))
        {
            *errorCode = "sequence";
            FLIGHT_CONTROLLER_HandleInvalid(controller);
            return false;
        }

        if (controller->haveTimestamp)
        {
            uint32_t deltaMs = message->timestamp_ms - controller->lastTimestampMs;
            if ((deltaMs == 0U) || (deltaMs > 1000U))
            {
                *errorCode = "timestamp";
                FLIGHT_CONTROLLER_HandleInvalid(controller);
                return false;
            }
            dtSeconds = (float)deltaMs * 0.001f;
        }

        updateResult = IMU_ProcessSample(&controller->imu, message, dtSeconds);
        if (updateResult == IMU_UPDATE_REJECTED)
        {
            *errorCode = "sensor";
            FLIGHT_CONTROLLER_HandleInvalid(controller);
            return false;
        }

        controller->lastSequence = message->sequence;
        controller->lastTimestampMs = message->timestamp_ms;
        controller->lastReceiveCycles = receiveCycles;
        controller->haveSequence = true;
        controller->haveTimestamp = true;
        controller->dataValid = true;
        controller->signalStatus = (updateResult == IMU_UPDATE_READY) ?
                                   FLIGHT_SIGNAL_OK : FLIGHT_SIGNAL_CALIBRATING;

        if (updateResult == IMU_UPDATE_READY)
        {
            IMU_GetAttitude(&controller->imu, &controller->attitude);
            if (!controller->pilot_mapper.initialized)
            {
                PILOT_MAPPER_Recenter(&controller->pilot_mapper, &controller->attitude);
            }
            PILOT_MAPPER_Update(&controller->pilot_mapper, &controller->attitude,
                           controller->throttle, dtSeconds, &controller->setpoint);
        }

        update_motors(controller);
        return true;
    }


    if (message->type == PROTOCOL_MESSAGE_CONFIG)
    {
        PILOT_MAPPER_Configure(&controller->pilot_mapper, message->deadband_deg,
                          message->sensitivity, message->max_angle_deg,
                          message->filter_tau_s);
        controller->imu.filter_tau_s = message->filter_tau_s;
        update_motors(controller);
        return true;
    }

    if (message->type != PROTOCOL_MESSAGE_COMMAND)
    {
        FLIGHT_CONTROLLER_HandleInvalid(controller);
        return false;
    }

    switch (message->command)
    {
        case PROTOCOL_COMMAND_ARM:
            if (controller->failsafe.latched)
            {
                *errorCode = "estop_latched";
                return false;
            }
            if (!controller->imu.calibrated)
            {
                *errorCode = "calibration_required";
                return false;
            }
            if (!sensor_is_fresh(controller, receiveCycles,
                                 SYSTEM_TIME_CyclesFromMs(1U)))
            {
                *errorCode = "sensor_stale";
                return false;
            }
            if (!FAILSAFE_TryArm(&controller->failsafe, true, true))
            {
                *errorCode = "arm_rejected";
                return false;
            }
            PID_Reset(&controller->attitudePid[0]);
            PID_Reset(&controller->attitudePid[1]);
            PID_Reset(&controller->ratePid[0]);
            PID_Reset(&controller->ratePid[1]);
            PID_Reset(&controller->ratePid[2]);
            controller->signalStatus = FLIGHT_SIGNAL_OK;
            break;
        case PROTOCOL_COMMAND_DISARM:
            disarm(controller, FAILSAFE_NOT_ARMED, false);
            break;
        case PROTOCOL_COMMAND_ESTOP:
            disarm(controller, FAILSAFE_EMERGENCY_STOP, true);
            controller->signalStatus = FLIGHT_SIGNAL_FAILSAFE;
            break;
        case PROTOCOL_COMMAND_RESET:
            if (controller->failsafe.latched &&
                controller->imu.calibrated &&
                sensor_is_fresh(controller, receiveCycles,
                                SYSTEM_TIME_CyclesFromMs(1U)))
            {
                controller->failsafe.latched = false;
                controller->failsafe.reason = FAILSAFE_NOT_ARMED;
                controller->signalStatus = FLIGHT_SIGNAL_OK;
            }
            else
            {
                *errorCode = "reset_recovery_not_ready";
                return false;
            }
            break;
        case PROTOCOL_COMMAND_CENTER:
            if (controller->imu.calibrated)
            {
                IMU_GetAttitude(&controller->imu, &controller->attitude);
                PILOT_MAPPER_Recenter(&controller->pilot_mapper, &controller->attitude);
                memset(&controller->setpoint, 0, sizeof(controller->setpoint));
                controller->setpoint.throttle = controller->throttle;
            }
            else
            {
                *errorCode = "not_calibrated";
                return false;
            }
            break;
        case PROTOCOL_COMMAND_SYNC:
            disarm(controller, FAILSAFE_NOT_ARMED, false);
            controller->dataValid = false;
            controller->haveSequence = false;
            controller->haveTimestamp = false;
            controller->signalStatus = FLIGHT_SIGNAL_WAITING;
            break;
        case PROTOCOL_COMMAND_SET_THROTTLE:
            if (!isfinite(message->value) ||
                (message->value < 0.0f) || (message->value > 1.0f))
            {
                *errorCode = "range";
                FLIGHT_CONTROLLER_HandleInvalid(controller);
                return false;
            }
            controller->throttle = message->value;
            controller->setpoint.throttle = message->value;
            break;
        default:
            *errorCode = "command";
            FLIGHT_CONTROLLER_HandleInvalid(controller);
            return false;
    }

    update_motors(controller);
    return true;
}


bool FLIGHT_CONTROLLER_HandleHilPacket(flight_controller_t *controller,
                                       const hil_packet_t *packet,
                                       uint32_t receiveCycles,
                                       uint32_t cyclesPerMs,
                                       const char **errorCode)
{
    protocol_message_t sample;
    sensor_sample_t hilSensor;

    if ((controller == NULL) || (packet == NULL) || (errorCode == NULL))
    {
        return false;
    }
    *errorCode = "hil_packet";
    controller->hilLastPacketReceiveCycles = receiveCycles;
    if (packet->type == HIL_PACKET_SYNC)
    {
        if (packet->payload_length != 0U)
        {
            return false;
        }
        disarm(controller, FAILSAFE_NOT_ARMED, false);
        controller->hilMode = true;
        controller->dataValid = false;
        controller->haveHilSensorSequence = false;
        controller->haveHilPilotSequence = false;
        controller->pilotValid = false;
        controller->haveHilCommandSequence = false;
        controller->haveTimestamp = false;
        controller->barometerReferenceValid = false;
        controller->haveHilControlStart = false;
        controller->hilControlPeriodUs = 0U;
        controller->hilControlDurationUs = 0U;
        controller->hilControlDeadlineMisses = 0U;
        controller->hilFailsafeCount = 0U;
        controller->altitudeEstimateM = 0.0f;
        controller->verticalVelocityEstimateMps = 0.0f;
        controller->lastHilGx = 0.0f;
        controller->lastHilGy = 0.0f;
        controller->lastHilGz = 0.0f;
        controller->signalStatus = FLIGHT_SIGNAL_WAITING;
        *errorCode = NULL;
        return true;
    }
    if (!controller->hilMode)
    {
        *errorCode = "hil_sync_required";
        return false;
    }

    if (packet->type == HIL_PACKET_PILOT_SETPOINT)
    {
        float roll;
        float pitch;
        float yawRate;
        uint16_t throttleOrAltitude;
        uint8_t pilotFlags;

        if ((packet->payload_length != 9U) ||
            (controller->haveHilPilotSequence &&
             !hil_sequence_is_newer(packet->sequence, controller->lastHilPilotSequence)))
        {
            *errorCode = "pilot_sequence";
            return false;
        }
        roll = (float)read_i16(&packet->payload[0]) * 0.01f;
        pitch = (float)read_i16(&packet->payload[2]) * 0.01f;
        yawRate = (float)read_i16(&packet->payload[4]) * 0.001f;
        throttleOrAltitude = read_u16(&packet->payload[6]);
        pilotFlags = packet->payload[8];
        if ((fabsf(roll) > 60.0f) || (fabsf(pitch) > 60.0f) ||
            (fabsf(yawRate) > 5.0f) ||
            ((pilotFlags & (uint8_t)~HIL_PILOT_FLAG_ALTITUDE_HOLD) != 0U) ||
            (((pilotFlags & HIL_PILOT_FLAG_ALTITUDE_HOLD) != 0U) ?
                 (throttleOrAltitude > HIL_ALTITUDE_HOLD_MAX_CM) :
                 (throttleOrAltitude > 1000U)))
        {
            *errorCode = "pilot_range";
            return false;
        }
        controller->setpoint.roll_deg = roll;
        controller->setpoint.pitch_deg = pitch;
        controller->hilYawRateRadS = yawRate;
        controller->setpoint.yaw_deg = yawRate *
            (controller->pilot_mapper.max_angle_deg / 5.0f);
        controller->altitudeHoldEnabled =
            (pilotFlags & HIL_PILOT_FLAG_ALTITUDE_HOLD) != 0U;
        if (controller->altitudeHoldEnabled)
        {
            controller->altitudeTargetM =
                (float)throttleOrAltitude * 0.01f;
            controller->throttle = 0.0f;
            controller->setpoint.throttle = 0.0f;
        }
        else
        {
            controller->throttle = (float)throttleOrAltitude * 0.001f;
            controller->setpoint.throttle = controller->throttle;
        }
        controller->lastHilPilotSequence = packet->sequence;
        controller->haveHilPilotSequence = true;
        controller->lastHilPilotCycles = receiveCycles;
        controller->pilotValid = true;
        *errorCode = NULL;
        return true;
    }

    if (packet->type == HIL_PACKET_COMMAND)
    {
        if (packet->payload_length != 1U)
        {
            return false;
        }
        if (controller->haveHilCommandSequence &&
            !hil_sequence_is_newer(packet->sequence,
                                   controller->hilLastCommandSequence))
        {
            *errorCode = "command_sequence";
            return false;
        }
        switch (packet->payload[0])
        {
            case HIL_COMMAND_DISARM:
                disarm(controller, FAILSAFE_NOT_ARMED, false);
                break;
            case HIL_COMMAND_ARM:
                if (controller->failsafe.latched)
                {
                    *errorCode = "estop_latched";
                    return false;
                }
                if (!controller->imu.calibrated)
                {
                    *errorCode = "calibration_required";
                    return false;
                }
                if (!pilot_is_fresh(controller, receiveCycles, cyclesPerMs) ||
                    !sensor_is_fresh(controller, receiveCycles, cyclesPerMs))
                {
                    *errorCode = "sensor_stale";
                    return false;
                }
                if (controller->setpoint.throttle > HIL_LOW_THROTTLE_ARM_MAX)
                {
                    *errorCode = "throttle_above_5_percent";
                    return false;
                }
                if (!FAILSAFE_TryArm(&controller->failsafe, true, true))
                {
                    *errorCode = "arm_rejected";
                    return false;
                }
                PID_Reset(&controller->attitudePid[0]);
                PID_Reset(&controller->attitudePid[1]);
                PID_Reset(&controller->ratePid[0]);
                PID_Reset(&controller->ratePid[1]);
                PID_Reset(&controller->ratePid[2]);
                if (controller->altitudeHoldEnabled)
                {
                    controller->altitudeTargetM = controller->altitudeEstimateM;
                    controller->setpoint.throttle = 0.0f;
                    controller->throttle = 0.0f;
                }
                controller->signalStatus = FLIGHT_SIGNAL_OK;
                break;
            case HIL_COMMAND_ESTOP:
                disarm(controller, FAILSAFE_EMERGENCY_STOP, true);
                controller->signalStatus = FLIGHT_SIGNAL_FAILSAFE;
                break;
            case HIL_COMMAND_RESET:
                if (controller->failsafe.latched &&
                    controller->imu.calibrated &&
                    sensor_is_fresh(controller, receiveCycles, cyclesPerMs) &&
                    pilot_is_fresh(controller, receiveCycles, cyclesPerMs))
                {
                    controller->failsafe.latched = false;
                    controller->failsafe.reason = FAILSAFE_NOT_ARMED;
                    controller->signalStatus = FLIGHT_SIGNAL_OK;
                }
                else
                {
                    *errorCode = "reset_recovery_not_ready";
                    return false;
                }
                break;
            default:
                *errorCode = "command";
                return false;
        }
            controller->hilLastCommandSequence = packet->sequence;
            controller->haveHilCommandSequence = true;
            if (!FAILSAFE_IsArmed(&controller->failsafe))
            {
                (void)MOTOR_MixQuadX(NULL, false, &controller->motors);
            }
            *errorCode = NULL;
            return true;
    }

    if (packet->type != HIL_PACKET_VIRTUAL_IMU)
    {
        *errorCode = "hil_type";
        return false;
    }
    if (!SENSOR_HAL_DecodeVirtualImu(packet, &hilSensor))
    {
        FLIGHT_CONTROLLER_HandleInvalid(controller);
        *errorCode = "sensor_range";
        return false;
    }
    if (controller->haveHilSensorSequence &&
        !hil_sequence_is_newer(hilSensor.sequence, controller->lastHilSensorSequence))
    {
        *errorCode = "sensor_sequence";
        return false;
    }

    memset(&sample, 0, sizeof(sample));
    sample.sequence = hilSensor.sequence;
    sample.timestamp_ms = hilSensor.timestamp_ms;
    sample.ax = hilSensor.ax;
    sample.ay = hilSensor.ay;
    sample.az = hilSensor.az;
    sample.gx = hilSensor.gx;
    sample.gy = hilSensor.gy;
    sample.gz = hilSensor.gz;
    if ((hilSensor.pressure_pa < 10000) || (hilSensor.pressure_pa > 120000))
    {
        *errorCode = "barometer_range";
        return false;
    }
    {
        float pressurePa = (float)hilSensor.pressure_pa;
        float dtSeconds = 0.01f;
        imu_update_result_t updateResult;
        if (controller->haveTimestamp)
        {
            uint32_t deltaMs = hilSensor.timestamp_ms - controller->lastTimestampMs;
            if ((deltaMs == 0U) || (deltaMs >= 0x80000000U))
            {
                *errorCode = "sensor_timestamp";
                return false;
            }
            if (deltaMs > 1000U)
            {
                record_hil_sensor_packet(controller, packet, receiveCycles);
                controller->dataValid = false;
                controller->signalStatus = FLIGHT_SIGNAL_STALE;
                disarm(controller, FAILSAFE_SENSOR_STALE, false);
                update_motors(controller);
                *errorCode = "sensor_timestamp";
                return false;
            }
            dtSeconds = (float)deltaMs * 0.001f;
        }

        updateResult = IMU_ProcessSample(&controller->imu, &sample, dtSeconds);
        record_hil_sensor_packet(controller, packet, receiveCycles);
        if (updateResult == IMU_UPDATE_REJECTED)
        {
            *errorCode = "sensor_invalid";
            FLIGHT_CONTROLLER_HandleInvalid(controller);
            return false;
        }

        controller->lastHilGx = hilSensor.gx;
        controller->lastHilGy = hilSensor.gy;
        controller->lastHilGz = hilSensor.gz;
        if (!controller->barometerReferenceValid)
        {
            controller->barometerReferencePa = pressurePa;
            controller->altitudeEstimateM = 0.0f;
            controller->verticalVelocityEstimateMps = 0.0f;
            controller->barometerReferenceValid = true;
        }
        else
        {
            float previousAltitudeM = controller->altitudeEstimateM;
            float measuredAltitudeM = -HIL_BAROMETER_SCALE_HEIGHT_M *
                logf(pressurePa / controller->barometerReferencePa);
            float measuredVelocityMps =
                (measuredAltitudeM - previousAltitudeM) / dtSeconds;
            float velocityAlpha = dtSeconds / (0.20f + dtSeconds);
            controller->altitudeEstimateM = measuredAltitudeM;
            controller->verticalVelocityEstimateMps += velocityAlpha *
                (measuredVelocityMps -
                 controller->verticalVelocityEstimateMps);
        }
        controller->dataValid = true;
        controller->signalStatus = updateResult == IMU_UPDATE_READY ?
            FLIGHT_SIGNAL_OK : FLIGHT_SIGNAL_CALIBRATING;
        if (updateResult == IMU_UPDATE_READY)
        {
            update_hil_motors(controller, dtSeconds, &sample, cyclesPerMs);
        }
        *errorCode = NULL;
        return true;
    }
}

void FLIGHT_CONTROLLER_HandleInvalid(flight_controller_t *controller)
{
    if (controller == NULL)
    {
        return;
    }

    controller->dataValid = false;
    controller->signalStatus = FLIGHT_SIGNAL_FAILSAFE;
    disarm(controller, FAILSAFE_INVALID_INPUT, false);
    update_motors(controller);
}

void FLIGHT_CONTROLLER_Tick(flight_controller_t *controller, uint32_t nowCycles,
                            uint32_t cyclesPerMs)
{
    uint32_t sensorTimeoutMs;

    if (controller == NULL)
    {
        return;
    }

    sensorTimeoutMs = controller->hilMode ? HIL_SENSOR_TIMEOUT_MS :
                                           FLIGHT_SENSOR_TIMEOUT_MS;
    if (controller->dataValid && (cyclesPerMs != 0U) &&
        ((uint32_t)(nowCycles - controller->lastReceiveCycles) >
         cyclesPerMs * sensorTimeoutMs))
    {
        controller->dataValid = false;
        controller->signalStatus = FLIGHT_SIGNAL_STALE;
        disarm(controller, FAILSAFE_SENSOR_STALE, false);
        update_motors(controller);
    }
    if (controller->hilMode && controller->pilotValid &&
        (cyclesPerMs != 0U) && !pilot_is_fresh(controller, nowCycles, cyclesPerMs))
    {
        controller->pilotValid = false;
        if (FAILSAFE_IsArmed(&controller->failsafe))
        {
            controller->signalStatus = FLIGHT_SIGNAL_STALE;
            disarm(controller, FAILSAFE_SENSOR_STALE, false);
            update_motors(controller);
        }
    }
}

void FLIGHT_CONTROLLER_GetMotorOutputs(flight_controller_t *controller,
                                       motor_outputs_t *outputs)
{
    if ((controller != NULL) && (outputs != NULL))
    {
        *outputs = controller->motors;
    }
}

bool FLIGHT_CONTROLLER_IsCalibrated(const flight_controller_t *controller)
{
    return (controller != NULL) && controller->imu.calibrated;
}

bool FLIGHT_CONTROLLER_IsArmed(const flight_controller_t *controller)
{
    return (controller != NULL) && FAILSAFE_IsArmed(&controller->failsafe);
}
