#include <math.h>
#include "vibration.h"
#include "lis3dsh.h"
#include "app_config.h"

/* Velocity RMS variables */
float velocity_rms_x_mmps = 0.0f;
float velocity_rms_y_mmps = 0.0f;
float velocity_rms_z_mmps = 0.0f;
float velocity_rms_max_mmps = 0.0f;

/* Vibration acquisition buffers */
AccelSampleVal_t accel_samples[VIBRATION_BUFFER_COUNT][NUM_SAMPLES];
VibrationBufferInfo_t vib_buffer_info[VIBRATION_BUFFER_COUNT];


/* Calculate velocity RMS for a single axis */
float Vibration_CalculateVelocityRMS(const AccelSampleVal_t *samples)
{
    float prev_acc[3] = {0};
    float prev_filtered[3] = {0};
    float velocity[3] = {0};
    float sum[3] = {0};
    float sum_sq[3] = {0};
    float rms[3] = {0};

    const float dt = VIBRATION_SAMPLE_INTERVAL_SEC;
    const float scale = LIS3DSH_SENSITIVITY_2G * GRAVITY_MPS2;
    const float alpha = 1.0f / (1.0f + 2.0f * VIBRATION_PI * VELOCITY_HPF_CUTOFF_HZ * dt);

    if (samples == NULL)
    {
        return -1.0f;
    }

    prev_acc[0] = samples[0].x_axis_val * scale;
    prev_acc[1] = samples[0].y_axis_val * scale;
    prev_acc[2] = samples[0].z_axis_val * scale;

    for (uint32_t i = 1; i < NUM_SAMPLES; i++)
    {
        float acc[3] = {samples[i].x_axis_val * scale, samples[i].y_axis_val * scale, samples[i].z_axis_val * scale};

        for (uint8_t axis = 0; axis < 3; axis++)
        {
            // High-pass filtering
            float filtered = alpha * (prev_filtered[axis] + acc[axis] - prev_acc[axis]);
            // Integrate acceleration to velocity
            velocity[axis] += (prev_filtered[axis] + filtered) * 0.5f * dt;
            sum[axis] += velocity[axis];
            sum_sq[axis] += velocity[axis] * velocity[axis];
            prev_acc[axis] = acc[axis];
            prev_filtered[axis] = filtered;
        }
    }

    // Calculate velocity RMS without DC offset
    for (uint8_t axis = 0; axis < 3; axis++)
    {
        float mean = sum[axis] / NUM_SAMPLES;
        float variance = (sum_sq[axis] / NUM_SAMPLES) - (mean * mean);

        rms[axis] = sqrtf(fmaxf(variance, 0.0f)) * MPS_TO_MMPS;
    }

    velocity_rms_x_mmps = rms[0];
    velocity_rms_y_mmps = rms[1];
    velocity_rms_z_mmps = rms[2];
    velocity_rms_max_mmps = fmaxf(rms[0], fmaxf(rms[1], rms[2]));

    return velocity_rms_max_mmps;
}


/* Vibration classification */

VibrationStatus_t Vibration_Classify(float rms_value)
{
    if (rms_value >= VIBRATION_CRITICAL_THRESHOLD)
    {
        return VIBRATION_CRITICAL;
    }
    else if (rms_value >= VIBRATION_ABNORMAL_THRESHOLD)
    {
        return VIBRATION_ABNORMAL;
    }
    else
    {
        return VIBRATION_NORMAL;
    }
}
