#ifndef FLIGHT_CONTROLLER_H
#define FLIGHT_CONTROLLER_H

#include "failsafe.h"
#include "pilot_mapper.h"
#include "hil_protocol.h"
#include "imu_processing.h"
#include "pid.h"
#include "motor_mixer.h"
#include "protocol.h"

#include <stdbool.h>
#include <stdint.h>

#define FLIGHT_SENSOR_TIMEOUT_MS 1500U

typedef enum
{
    FLIGHT_SIGNAL_WAITING = 0,
    FLIGHT_SIGNAL_CALIBRATING,
    FLIGHT_SIGNAL_OK,
    FLIGHT_SIGNAL_STALE,
    FLIGHT_SIGNAL_FAILSAFE
} flight_signal_status_t;

typedef struct
{
    imu_processor_t imu;
    pilot_mapper_t pilot_mapper;
    failsafe_state_t failsafe;
    pilot_setpoint_t setpoint;
    attitude_t attitude;
    motor_outputs_t motors;
    pid_controller_t attitudePid[2];
    pid_controller_t ratePid[3];
    uint32_t lastSequence;
    uint32_t lastHilPilotCycles;
    uint32_t lastTimestampMs;
    uint32_t lastReceiveCycles;
    uint32_t hilLastPacketReceiveCycles;
    uint32_t hilLastControlStartCycles;
    uint16_t hilLastCommandSequence;
    uint16_t hilControlPeriodUs;
    uint16_t hilControlDurationUs;
    uint16_t hilControlDeadlineMisses;
    uint16_t hilFailsafeCount;
    uint16_t lastHilSensorSequence;
    uint16_t lastHilPilotSequence;
    float throttle;
    float hilYawRateRadS;
    float lastHilGx;
    float lastHilGy;
    float lastHilGz;
    float barometerReferencePa;
    float altitudeEstimateM;
    float verticalVelocityEstimateMps;
    float altitudeTargetM;
    bool haveSequence;
    bool haveHilSensorSequence;
    bool haveHilPilotSequence;
    bool haveHilCommandSequence;
    bool haveHilControlStart;
    bool haveTimestamp;
    bool pilotValid;
    bool hilMode;
    bool dataValid;
    bool barometerReferenceValid;
    bool altitudeHoldEnabled;
    flight_signal_status_t signalStatus;
} flight_controller_t;

void FLIGHT_CONTROLLER_Init(flight_controller_t *controller);
bool FLIGHT_CONTROLLER_HandleMessage(flight_controller_t *controller,
                                     const protocol_message_t *message,
                                     uint32_t receiveCycles,
                                     const char **errorCode);
bool FLIGHT_CONTROLLER_HandleHilPacket(flight_controller_t *controller,
                                       const hil_packet_t *packet,
                                       uint32_t receiveCycles,
                                       uint32_t cyclesPerMs,
                                       const char **errorCode);
void FLIGHT_CONTROLLER_HandleInvalid(flight_controller_t *controller);
void FLIGHT_CONTROLLER_Tick(flight_controller_t *controller, uint32_t nowCycles,
                            uint32_t cyclesPerMs);
void FLIGHT_CONTROLLER_GetMotorOutputs(flight_controller_t *controller,
                                       motor_outputs_t *outputs);
bool FLIGHT_CONTROLLER_IsCalibrated(const flight_controller_t *controller);
bool FLIGHT_CONTROLLER_IsArmed(const flight_controller_t *controller);

#endif
