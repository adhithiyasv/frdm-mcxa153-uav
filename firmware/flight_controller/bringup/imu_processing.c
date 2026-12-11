#include "imu_processing.h"

#include <math.h>
#include <string.h>

#define GRAVITY_MPS2 9.80665f
#define CALIBRATION_SAMPLES 10U

static float radians_to_degrees(float radians)
{
    return radians * 57.29577951308232f;
}

static float wrap_degrees(float degrees)
{
    while (degrees > 180.0f) degrees -= 360.0f;
    while (degrees < -180.0f) degrees += 360.0f;
    return degrees;
}

static void accelerometer_angles(const protocol_message_t *sample, float *roll, float *pitch)
{
    *roll = radians_to_degrees(atan2f(sample->ay, sample->az));
    *pitch = radians_to_degrees(atan2f(-sample->ax, sqrtf((sample->ay * sample->ay) +
                                                          (sample->az * sample->az))));
}

void IMU_ProcessorInit(imu_processor_t *processor, float filterTauSeconds)
{
    if (processor == NULL)
    {
        return;
    }

    memset(processor, 0, sizeof(*processor));
    processor->filter_tau_s = filterTauSeconds;
}

imu_update_result_t IMU_ProcessSample(imu_processor_t *processor,
                                      const protocol_message_t *sample,
                                      float dtSeconds)
{
    float accMagnitude;
    float accelRoll;
    float accelPitch;

    if ((processor == NULL) || (sample == NULL) || !isfinite(dtSeconds) ||
        (dtSeconds <= 0.0f) || (dtSeconds > 1.0f))
    {
        return IMU_UPDATE_REJECTED;
    }

    accMagnitude = sqrtf((sample->ax * sample->ax) +
                         (sample->ay * sample->ay) +
                         (sample->az * sample->az));
    /* Low-specific-force samples still support gyro propagation. */
    if (!isfinite(accMagnitude) || (accMagnitude > 40.0f))
    {
        return IMU_UPDATE_REJECTED;
    }

    accelerometer_angles(sample, &accelRoll, &accelPitch);
    if (!isfinite(accelRoll) || !isfinite(accelPitch))
    {
        return IMU_UPDATE_REJECTED;
    }

    if (!processor->calibrated)
    {
        float gyroMagnitude = sqrtf((sample->gx * sample->gx) +
                                    (sample->gy * sample->gy) +
                                    (sample->gz * sample->gz));

        if ((gyroMagnitude < 0.15f) && (accMagnitude > 7.0f) && (accMagnitude < 12.5f))
        {
            processor->calibration_gx_sum += sample->gx;
            processor->calibration_gy_sum += sample->gy;
            processor->calibration_gz_sum += sample->gz;
            processor->calibration_roll_sum += accelRoll;
            processor->calibration_pitch_sum += accelPitch;
            processor->calibration_count++;
        }
        else if (processor->calibration_count > 0U)
        {
            processor->calibration_gx_sum = 0.0f;
            processor->calibration_gy_sum = 0.0f;
            processor->calibration_gz_sum = 0.0f;
            processor->calibration_roll_sum = 0.0f;
            processor->calibration_pitch_sum = 0.0f;
            processor->calibration_count = 0U;
            processor->calibration_restarts++;
        }

        if (processor->calibration_count >= CALIBRATION_SAMPLES)
        {
            float count = (float)processor->calibration_count;
            processor->gyro_bias_x = processor->calibration_gx_sum / count;
            processor->gyro_bias_y = processor->calibration_gy_sum / count;
            processor->gyro_bias_z = processor->calibration_gz_sum / count;
            processor->neutral_roll_deg = processor->calibration_roll_sum / count;
            processor->neutral_pitch_deg = processor->calibration_pitch_sum / count;
            processor->roll_deg = processor->neutral_roll_deg;
            processor->pitch_deg = processor->neutral_pitch_deg;
            processor->yaw_deg = 0.0f;
            processor->attitude_initialized = true;
            processor->calibrated = true;
            return IMU_UPDATE_READY;
        }

        return IMU_UPDATE_CALIBRATING;
    }

    if (!processor->attitude_initialized)
    {
        processor->roll_deg = accelRoll;
        processor->pitch_deg = accelPitch;
        processor->attitude_initialized = true;
    }

    processor->roll_deg += radians_to_degrees((sample->gx - processor->gyro_bias_x) * dtSeconds);
    processor->pitch_deg += radians_to_degrees((sample->gy - processor->gyro_bias_y) * dtSeconds);
    processor->yaw_deg += radians_to_degrees((sample->gz - processor->gyro_bias_z) * dtSeconds);
    processor->roll_deg = wrap_degrees(processor->roll_deg);
    processor->pitch_deg = wrap_degrees(processor->pitch_deg);
    processor->yaw_deg = wrap_degrees(processor->yaw_deg);

    if ((accMagnitude > (0.75f * GRAVITY_MPS2)) &&
        (accMagnitude < (1.25f * GRAVITY_MPS2)))
    {
        float alpha = processor->filter_tau_s / (processor->filter_tau_s + dtSeconds);
        processor->roll_deg = (alpha * processor->roll_deg) + ((1.0f - alpha) * accelRoll);
        processor->pitch_deg = (alpha * processor->pitch_deg) + ((1.0f - alpha) * accelPitch);
    }

    if (!isfinite(processor->roll_deg) || !isfinite(processor->pitch_deg) ||
        !isfinite(processor->yaw_deg))
    {
        processor->calibrated = false;
        processor->attitude_initialized = false;
        return IMU_UPDATE_REJECTED;
    }

    return IMU_UPDATE_READY;
}

void IMU_GetAttitude(const imu_processor_t *processor, attitude_t *attitude)
{
    if ((processor == NULL) || (attitude == NULL))
    {
        return;
    }

    attitude->roll_deg = processor->roll_deg - processor->neutral_roll_deg;
    attitude->pitch_deg = processor->pitch_deg - processor->neutral_pitch_deg;
    attitude->yaw_deg = processor->yaw_deg;
}
