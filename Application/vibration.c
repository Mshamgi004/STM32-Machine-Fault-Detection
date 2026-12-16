#include <math.h>
#include "vibration.h"
#include "lis3dsh.h"
#include "app_config.h"

/* RMS variables */

float rms_x_g = 0.0f;
float rms_y_g = 0.0f;
float rms_z_g = 0.0f;
float rms_3d_g = 0.0f;


// Calculate vibration RMS
float Vibration_CalculateRMS(const AccelSampleVal_t *samples)
{
    int32_t sum_x = 0;
    int32_t sum_y = 0;
    int32_t sum_z = 0;

    float avg_x = 0.0f;
    float avg_y = 0.0f;
    float avg_z = 0.0f;

    float sum_sq_x = 0.0f;
    float sum_sq_y = 0.0f;
    float sum_sq_z = 0.0f;

    float rms_x_counts = 0.0f;
    float rms_y_counts = 0.0f;
    float rms_z_counts = 0.0f;

    // Validate input parameter
    if (samples == NULL)
    {
        return -1.0f;
    }

    // Calculate sum of X, Y and Z samples
    for (uint32_t i = 0; i < NUM_SAMPLES; i++)
    {
        sum_x = sum_x + samples[i].x_axis_val;
        sum_y = sum_y + samples[i].y_axis_val;
        sum_z = sum_z + samples[i].z_axis_val;
    }

    // Calculate mean of each axis
    avg_x = (float)sum_x / NUM_SAMPLES;
    avg_y = (float)sum_y / NUM_SAMPLES;
    avg_z = (float)sum_z / NUM_SAMPLES;

    // Calculate deviations from mean
    for (uint32_t i = 0; i < NUM_SAMPLES; i++)
    {
        float x_deviation = (float)samples[i].x_axis_val - avg_x;
        float y_deviation = (float)samples[i].y_axis_val - avg_y;
        float z_deviation = (float)samples[i].z_axis_val - avg_z;

        // Square the deviations
        sum_sq_x = sum_sq_x + (x_deviation * x_deviation);
        sum_sq_y = sum_sq_y + (y_deviation * y_deviation);
        sum_sq_z = sum_sq_z + (z_deviation * z_deviation);
    }

    // Calculate the mean for RMS values of each x,y and z
    rms_x_counts = sqrtf(sum_sq_x / NUM_SAMPLES);
    rms_y_counts = sqrtf(sum_sq_y / NUM_SAMPLES);
    rms_z_counts = sqrtf(sum_sq_z / NUM_SAMPLES);

    // Convert raw counts into g
    rms_x_g = rms_x_counts * LIS3DSH_SENSITIVITY_2G;
    rms_y_g = rms_y_counts * LIS3DSH_SENSITIVITY_2G;
    rms_z_g = rms_z_counts * LIS3DSH_SENSITIVITY_2G;

    // Calculate combined RMS
    rms_3d_g = sqrtf((rms_x_g * rms_x_g) + (rms_y_g * rms_y_g) + (rms_z_g * rms_z_g));

    return rms_3d_g;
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
