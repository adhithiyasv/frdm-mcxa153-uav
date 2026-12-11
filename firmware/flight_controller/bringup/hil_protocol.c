#include "hil_protocol.h"

#include <string.h>

#define HIL_SYNC_0 0xA5U
#define HIL_SYNC_1 0x5AU
#define HIL_HEADER_SIZE 11U
#define HIL_OVERHEAD_SIZE 13U

static uint16_t read_u16(const uint8_t *data)
{
    return (uint16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8U));
}

static uint32_t read_u32(const uint8_t *data)
{
    return (uint32_t)data[0] |
           ((uint32_t)data[1] << 8U) |
           ((uint32_t)data[2] << 16U) |
           ((uint32_t)data[3] << 24U);
}

static void write_u16(uint8_t *data, uint16_t value)
{
    data[0] = (uint8_t)(value & 0xFFU);
    data[1] = (uint8_t)(value >> 8U);
}

static void write_u32(uint8_t *data, uint32_t value)
{
    data[0] = (uint8_t)(value & 0xFFU);
    data[1] = (uint8_t)((value >> 8U) & 0xFFU);
    data[2] = (uint8_t)((value >> 16U) & 0xFFU);
    data[3] = (uint8_t)(value >> 24U);
}

uint16_t HIL_Crc16(const uint8_t *data, uint32_t length)
{
    uint16_t crc = 0xFFFFU;
    uint32_t index;
    uint8_t bit;

    if (data == NULL)
    {
        return 0U;
    }

    for (index = 0U; index < length; index++)
    {
        crc ^= (uint16_t)data[index] << 8U;
        for (bit = 0U; bit < 8U; bit++)
        {
            crc = (crc & 0x8000U) ? (uint16_t)((crc << 1U) ^ 0x1021U) :
                                    (uint16_t)(crc << 1U);
        }
    }
    return crc;
}

bool HIL_Decode(const uint8_t *frame, uint32_t frameLength,
                hil_packet_t *packet)
{
    uint8_t payloadLength;
    uint16_t expectedCrc;
    uint16_t actualCrc;

    if ((frame == NULL) || (packet == NULL) ||
        (frameLength < HIL_OVERHEAD_SIZE) ||
        (frame[0] != HIL_SYNC_0) || (frame[1] != HIL_SYNC_1) ||
        (frame[2] != HIL_PROTOCOL_VERSION))
    {
        return false;
    }

    payloadLength = frame[10];
    if ((payloadLength > HIL_PAYLOAD_MAX) ||
        (frameLength != HIL_OVERHEAD_SIZE + payloadLength))
    {
        return false;
    }

    expectedCrc = read_u16(&frame[HIL_HEADER_SIZE + payloadLength]);
    actualCrc = HIL_Crc16(&frame[2], 9U + payloadLength);
    if (actualCrc != expectedCrc)
    {
        return false;
    }

    packet->type = frame[3];
    packet->sequence = read_u16(&frame[4]);
    packet->timestamp_ms = read_u32(&frame[6]);
    packet->payload_length = payloadLength;
    if (payloadLength > 0U)
    {
        (void)memcpy(packet->payload, &frame[HIL_HEADER_SIZE], payloadLength);
    }
    return true;
}

bool HIL_Encode(const hil_packet_t *packet, uint8_t *frame,
                uint32_t capacity, uint32_t *frameLength)
{
    uint32_t totalLength;
    uint16_t crc;

    if ((packet == NULL) || (frame == NULL) || (frameLength == NULL) ||
        (packet->payload_length > HIL_PAYLOAD_MAX))
    {
        return false;
    }
    totalLength = HIL_OVERHEAD_SIZE + packet->payload_length;
    if (capacity < totalLength)
    {
        return false;
    }

    frame[0] = HIL_SYNC_0;
    frame[1] = HIL_SYNC_1;
    frame[2] = HIL_PROTOCOL_VERSION;
    frame[3] = packet->type;
    write_u16(&frame[4], packet->sequence);
    write_u32(&frame[6], packet->timestamp_ms);
    frame[10] = packet->payload_length;
    if (packet->payload_length > 0U)
    {
        (void)memcpy(&frame[HIL_HEADER_SIZE], packet->payload,
                     packet->payload_length);
    }
    crc = HIL_Crc16(&frame[2], 9U + packet->payload_length);
    write_u16(&frame[HIL_HEADER_SIZE + packet->payload_length], crc);
    *frameLength = totalLength;
    return true;
}
