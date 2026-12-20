#include "sensor_hal.h"

#include <math.h>
#include <string.h>

#if !defined(FC_MODE_HIL)
#error "sensor_hal_hil.c is only available in FC_MODE_HIL."
#endif

static int32_t read_i32(const uint8_t *data)
{
    uint32_t value = (uint32_t)data[0] |
                     ((uint32_t)data[1] << 8U) |
                     ((uint32_t)data[2] << 16U) |
                     ((uint32_t)data[3] << 24U);
    return (int32_t)value;
}

bool SENSOR_HAL_DecodeVirtualImu(const hil_packet_t *packet,
                                 sensor_sample_t *sample)
{
    if ((packet == NULL) || (sample == NULL) ||
        (packet->type != HIL_PACKET_VIRTUAL_IMU) ||
        (packet->payload_length != 28U))
    {
        return false;
    }

    memset(sample, 0, sizeof(*sample));
    sample->sequence = packet->sequence;
    sample->timestamp_ms = packet->timestamp_ms;
    sample->ax = -(float)read_i32(&packet->payload[0]) * 0.001f;
    sample->ay = -(float)read_i32(&packet->payload[4]) * 0.001f;
    sample->az = -(float)read_i32(&packet->payload[8]) * 0.001f;
    sample->gx = (float)read_i32(&packet->payload[12]) * 0.00001f;
    sample->gy = (float)read_i32(&packet->payload[16]) * 0.00001f;
    sample->gz = (float)read_i32(&packet->payload[20]) * 0.00001f;
    sample->pressure_pa = read_i32(&packet->payload[24]);
    if (!isfinite(sample->ax) || !isfinite(sample->ay) ||
        !isfinite(sample->az) || (fabsf(sample->ax) > 156.0f) ||
        (fabsf(sample->ay) > 156.0f) || (fabsf(sample->az) > 156.0f) ||
        !isfinite(sample->gx) || !isfinite(sample->gy) ||
        !isfinite(sample->gz) || (fabsf(sample->gx) > 35.0f) ||
        (fabsf(sample->gy) > 35.0f) || (fabsf(sample->gz) > 35.0f) ||
        (sample->pressure_pa < 10000) || (sample->pressure_pa > 120000))
    {
        return false;
    }
    return true;
}
