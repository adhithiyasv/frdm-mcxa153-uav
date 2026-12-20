#include "protocol.h"

#include <errno.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#define TOKEN_COUNT_MAX 10U

static bool split_tokens(char *line, char **tokens, uint32_t expected)
{
    uint32_t count = 0U;
    char *cursor = line;

    while (count < expected)
    {
        tokens[count++] = cursor;
        cursor = strchr(cursor, ',');
        if (cursor == NULL)
        {
            break;
        }
        *cursor++ = '\0';
    }

    return (count == expected) && (cursor == NULL);
}

static bool parse_u32(const char *text, uint32_t *value)
{
    char *end;
    unsigned long parsed;

    if ((text == NULL) || (*text < '0') || (*text > '9'))
    {
        return false;
    }

    errno = 0;
    parsed = strtoul(text, &end, 10);
    if ((errno != 0) || (*end != '\0') || (parsed > UINT32_MAX))
    {
        return false;
    }

    *value = (uint32_t)parsed;
    return true;
}

static bool parse_float(const char *text, float minimum, float maximum, float *value)
{
    char *end;
    float parsed;

    if ((text == NULL) || (*text == '\0') ||
        (*text == ' ') || (*text == '\t') ||
        ((text[0] == '0') && ((text[1] == 'x') || (text[1] == 'X'))) ||
        (((text[0] == '+') || (text[0] == '-')) &&
         (text[1] == '0') && ((text[2] == 'x') || (text[2] == 'X'))))
    {
        return false;
    }

    errno = 0;
    parsed = strtof(text, &end);
    if ((errno != 0) || (*end != '\0') || !isfinite(parsed) ||
        (parsed < minimum) || (parsed > maximum))
    {
        return false;
    }

    *value = parsed;
    return true;
}

bool PROTOCOL_Parse(char *line, protocol_message_t *message, const char **errorCode)
{
    char *tokens[TOKEN_COUNT_MAX];
    uint32_t index;
    uint32_t expected;

    if ((line == NULL) || (message == NULL) || (errorCode == NULL))
    {
        return false;
    }

    *errorCode = "format";
    memset(message, 0, sizeof(*message));
    expected = (strncmp(line, "IMU,", 4U) == 0) ? 9U :
               (strncmp(line, "CONFIG,", 7U) == 0) ? 5U : 0U;

    if (strncmp(line, "COMMAND,", 8U) == 0)
    {
        char *command = line + 8U;
        char *separator = strchr(command, ',');
        float throttle;

        if (separator == NULL)
        {
            if (strcmp(command, "ARM") == 0) message->command = PROTOCOL_COMMAND_ARM;
            else if (strcmp(command, "DISARM") == 0) message->command = PROTOCOL_COMMAND_DISARM;
            else if (strcmp(command, "ESTOP") == 0) message->command = PROTOCOL_COMMAND_ESTOP;
            else if (strcmp(command, "RESET") == 0) message->command = PROTOCOL_COMMAND_RESET;
            else if (strcmp(command, "CENTER") == 0) message->command = PROTOCOL_COMMAND_CENTER;
            else if (strcmp(command, "SYNC") == 0) message->command = PROTOCOL_COMMAND_SYNC;
            else return false;
        }
        else
        {
            *separator++ = '\0';
            if ((strcmp(command, "THROTTLE") != 0) ||
                (strchr(separator, ',') != NULL) ||
                !parse_float(separator, 0.0f, 1.0f, &throttle))
            {
                *errorCode = "range";
                return false;
            }
            message->command = PROTOCOL_COMMAND_SET_THROTTLE;
            message->value = throttle;
        }

        message->type = PROTOCOL_MESSAGE_COMMAND;
        return true;
    }

    if ((expected == 0U) || !split_tokens(line, tokens, expected))
    {
        return false;
    }

    if (expected == 9U)
    {
        if ((strcmp(tokens[0], "IMU") != 0) ||
            !parse_u32(tokens[1], &message->sequence) ||
            !parse_u32(tokens[2], &message->timestamp_ms))
        {
            return false;
        }

        for (index = 0U; index < 6U; index++)
        {
            float *fields[] = {&message->ax, &message->ay, &message->az,
                               &message->gx, &message->gy, &message->gz};
            float minimum = (index < 3U) ? -156.0f : -35.0f;
            float maximum = (index < 3U) ? 156.0f : 35.0f;
            if (!parse_float(tokens[index + 3U], minimum, maximum, fields[index]))
            {
                *errorCode = "range";
                return false;
            }
        }

        message->type = PROTOCOL_MESSAGE_IMU;
        return true;
    }

    if ((strcmp(tokens[0], "CONFIG") != 0) ||
        !parse_float(tokens[1], 0.0f, 15.0f, &message->deadband_deg) ||
        !parse_float(tokens[2], 0.1f, 3.0f, &message->sensitivity) ||
        !parse_float(tokens[3], 5.0f, 60.0f, &message->max_angle_deg) ||
        !parse_float(tokens[4], 0.05f, 5.0f, &message->filter_tau_s))
    {
        *errorCode = "range";
        return false;
    }

    message->type = PROTOCOL_MESSAGE_CONFIG;
    return true;
}
