#ifndef IMU_PROCESSING_H
#define IMU_PROCESSING_H

#include "protocol.h"

#include <stdbool.h>
#include <stdint.h>

typedef enum
{
    IMU_UPDATE_REJECTED = 0,
    IMU_UPDATE_CALIBRATING,
    IMU_UPDATE_READY
} imu_update_result_t;

typedef struct
{
    float roll_deg;
    float pitch_deg;
    float yaw_deg;
} attitude_t;

typedef struct
{
    float gyro_bias_x;
    float gyro_bias_y;
    float gyro_bias_z;
    float neutral_roll_deg;
    float neutral_pitch_deg;
    float filter_tau_s;
    float roll_deg;
    float pitch_deg;
    float yaw_deg;
    float calibration_roll_sum;
    float calibration_pitch_sum;
    float calibration_gx_sum;
    float calibration_gy_sum;
    float calibration_gz_sum;
    uint32_t calibration_restarts;
    uint16_t calibration_count;
    bool calibrated;
    bool attitude_initialized;
} imu_processor_t;

void IMU_ProcessorInit(imu_processor_t *processor, float filterTauSeconds);
imu_update_result_t IMU_ProcessSample(imu_processor_t *processor,
                                      const protocol_message_t *sample,
                                      float dtSeconds);
void IMU_GetAttitude(const imu_processor_t *processor, attitude_t *attitude);

#endif
