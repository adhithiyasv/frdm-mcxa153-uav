#ifndef SENSOR_HAL_H
#define SENSOR_HAL_H

#include "hil_protocol.h"

#include <stdbool.h>
#include <stdint.h>

#if defined(FC_MODE_HIL) == defined(FC_MODE_HARDWARE)
#error "Define exactly one of FC_MODE_HIL or FC_MODE_HARDWARE."
#endif

typedef struct
{
    uint16_t sequence;
    uint32_t timestamp_ms;
    float ax;
    float ay;
    float az;
    float gx;
    float gy;
    float gz;
    int32_t pressure_pa;
} sensor_sample_t;

#if defined(FC_MODE_HIL)
bool SENSOR_HAL_DecodeVirtualImu(const hil_packet_t *packet,
                                 sensor_sample_t *sample);
#else
bool SENSOR_HAL_Acquire(sensor_sample_t *sample);
#endif

#endif
