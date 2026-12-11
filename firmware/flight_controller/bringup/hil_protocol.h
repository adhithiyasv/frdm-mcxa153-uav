#ifndef HIL_PROTOCOL_H
#define HIL_PROTOCOL_H

#include <stdbool.h>
#include <stdint.h>

#define HIL_PROTOCOL_VERSION 1U
#define HIL_FRAME_MAX 61U
#define HIL_PAYLOAD_MAX 48U
#define HIL_PILOT_FLAG_ALTITUDE_HOLD 0x01U
#define HIL_ALTITUDE_HOLD_MAX_CM 2000U
#define HIL_MOTOR_FLAG_ARMED 0x01U
#define HIL_MOTOR_FLAG_CALIBRATED 0x02U
#define HIL_MOTOR_FLAG_ALTITUDE_HOLD 0x04U
#define HIL_MOTOR_FLAG_SENSOR_VALID 0x08U
#define HIL_MOTOR_FLAG_FAILSAFE_LATCHED 0x10U

typedef enum
{
    HIL_PACKET_SYNC = 1U,
    HIL_PACKET_PILOT_SETPOINT = 2U,
    HIL_PACKET_VIRTUAL_IMU = 3U,
    HIL_PACKET_COMMAND = 4U,
    HIL_PACKET_MOTOR_TELEMETRY = 0x81U
} hil_packet_type_t;

typedef enum
{
    HIL_COMMAND_DISARM = 0U,
    HIL_COMMAND_ARM = 1U,
    HIL_COMMAND_ESTOP = 2U,
    HIL_COMMAND_RESET = 3U
} hil_command_t;

typedef struct hil_packet
{
    uint8_t type;
    uint16_t sequence;
    uint32_t timestamp_ms;
    uint8_t payload_length;
    uint8_t payload[HIL_PAYLOAD_MAX];
} hil_packet_t;

uint16_t HIL_Crc16(const uint8_t *data, uint32_t length);
bool HIL_Decode(const uint8_t *frame, uint32_t frameLength,
                hil_packet_t *packet);
bool HIL_Encode(const hil_packet_t *packet, uint8_t *frame,
                uint32_t capacity, uint32_t *frameLength);

#endif
