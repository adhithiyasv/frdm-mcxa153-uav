#include "imu_processing.h"

#include <math.h>
#include <string.h>

#define GRAVITY_MPS2 9.80665f
#define CALIBRATION_SAMPLES 10U
#define DEGREES_TO_RADIANS 0.017453292519943295f

static float radians_to_degrees(float radians)
{
    return radians * 57.29577951308232f;
}

static float wrap_degrees(float degrees)
{
    float wrapped;
    if (!isfinite(degrees))
    {
        return 0.0f;
    }
    wrapped = fmodf(degrees + 180.0f, 360.0f);
    if (wrapped < 0.0f)
    {
        wrapped += 360.0f;
    }
    return wrapped - 180.0f;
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
    float rollRadians;
    float pitchRadians;
    float cosPitch;
    float bodyRateCoupling;
    float rollRate;
    float pitchRate;
    float yawRate;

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

    rollRadians = processor->roll_deg * DEGREES_TO_RADIANS;
    pitchRadians = processor->pitch_deg * DEGREES_TO_RADIANS;
    cosPitch = cosf(pitchRadians);
    if (!isfinite(rollRadians) || !isfinite(pitchRadians) ||
        (fabsf(cosPitch) < 0.1f))
    {
        return IMU_UPDATE_REJECTED;
    }

    /* Convert FRD body rates to 3-2-1 Euler rates. */
    bodyRateCoupling = ((sample->gy - processor->gyro_bias_y) *
                        sinf(rollRadians)) +
                       ((sample->gz - processor->gyro_bias_z) *
                        cosf(rollRadians));
    rollRate = (sample->gx - processor->gyro_bias_x) +
               (tanf(pitchRadians) * bodyRateCoupling);
    pitchRate = ((sample->gy - processor->gyro_bias_y) *
                 cosf(rollRadians)) -
                ((sample->gz - processor->gyro_bias_z) *
                 sinf(rollRadians));
    yawRate = bodyRateCoupling / cosPitch;

    processor->roll_deg += radians_to_degrees(rollRate * dtSeconds);
    processor->pitch_deg += radians_to_degrees(pitchRate * dtSeconds);
    processor->yaw_deg += radians_to_degrees(yawRate * dtSeconds);
    processor->roll_deg = wrap_degrees(processor->roll_deg);
    processor->pitch_deg = wrap_degrees(processor->pitch_deg);
    processor->yaw_deg = wrap_degrees(processor->yaw_deg);

    /* Restrict gravity correction to samples with near-gravity specific force. */
    if ((accMagnitude > (0.95f * GRAVITY_MPS2)) &&
        (accMagnitude < (1.05f * GRAVITY_MPS2)))
    {
        float alpha = processor->filter_tau_s / (processor->filter_tau_s + dtSeconds);
        processor->roll_deg = wrap_degrees(
            processor->roll_deg + (1.0f - alpha) *
            wrap_degrees(accelRoll - processor->roll_deg));
        processor->pitch_deg = wrap_degrees(
            processor->pitch_deg + (1.0f - alpha) *
            wrap_degrees(accelPitch - processor->pitch_deg));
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

    attitude->roll_deg = wrap_degrees(
        processor->roll_deg - processor->neutral_roll_deg);
    attitude->pitch_deg = wrap_degrees(
        processor->pitch_deg - processor->neutral_pitch_deg);
    attitude->yaw_deg = processor->yaw_deg;
}
