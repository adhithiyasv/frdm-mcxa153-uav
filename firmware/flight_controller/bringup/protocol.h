#ifndef PROTOCOL_H
#define PROTOCOL_H

#include <stdbool.h>
#include <stdint.h>

#define PROTOCOL_LINE_MAX 160U

typedef enum
{
    PROTOCOL_MESSAGE_INVALID = 0,
    PROTOCOL_MESSAGE_IMU,
    PROTOCOL_MESSAGE_COMMAND,
    PROTOCOL_MESSAGE_CONFIG
} protocol_message_type_t;

typedef enum
{
    PROTOCOL_COMMAND_NONE = 0,
    PROTOCOL_COMMAND_ARM,
    PROTOCOL_COMMAND_DISARM,
    PROTOCOL_COMMAND_ESTOP,
    PROTOCOL_COMMAND_RESET,
    PROTOCOL_COMMAND_CENTER,
    PROTOCOL_COMMAND_SYNC,
    PROTOCOL_COMMAND_SET_THROTTLE
} protocol_command_t;

typedef struct
{
    protocol_message_type_t type;
    uint32_t sequence;
    uint32_t timestamp_ms;
    float ax;
    float ay;
    float az;
    float gx;
    float gy;
    float gz;
    protocol_command_t command;
    float value;
    float deadband_deg;
    float sensitivity;
    float max_angle_deg;
    float filter_tau_s;
} protocol_message_t;

bool PROTOCOL_Parse(char *line, protocol_message_t *message, const char **errorCode);

#endif
