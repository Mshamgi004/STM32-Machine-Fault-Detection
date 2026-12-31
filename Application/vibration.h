#ifndef VIBRATION_H
#define VIBRATION_H

#include <stdint.h>
#include "lis3dsh.h"
#include "app_config.h"

/* Vibration thresholds */
#define VIBRATION_BUFFER_COUNT          2

/* Velocity RMS configuration */

#define VIBRATION_SAMPLING_RATE_HZ      400.0f
#define VIBRATION_SAMPLE_INTERVAL_SEC   (1.0f / VIBRATION_SAMPLING_RATE_HZ)

#define GRAVITY_MPS2                    9.80665f
#define VIBRATION_PI                    3.14159265f
#define MPS_TO_MMPS                     1000.0f

#define VELOCITY_HPF_CUTOFF_HZ          10.0f

/* Velocity thresholds (mm/s) */

#define VIBRATION_ABNORMAL_THRESHOLD     4.5f
#define VIBRATION_CRITICAL_THRESHOLD     7.0f

/* Vibration classification */
typedef enum
{
    VIBRATION_NORMAL = 0,
    VIBRATION_ABNORMAL,
    VIBRATION_CRITICAL
} VibrationStatus_t;


typedef struct
{
    uint32_t cycle_id;
    uint32_t timestamp_ms;
    uint32_t acquisition_duration_ms;
    float rms_g;
    float velocity_rms_mmps;
    VibrationStatus_t status;
    RTC_Timestamp_t rtc_timestamp;
} VibrationData_t;


typedef struct
{
    uint32_t cycle_id;
    uint32_t timestamp_ms;
    uint32_t acquisition_duration_ms;
    RTC_Timestamp_t rtc_timestamp;
} VibrationBufferInfo_t;

/* Velocity RMS variables (mm/s) */

extern float velocity_rms_x_mmps;
extern float velocity_rms_y_mmps;
extern float velocity_rms_z_mmps;
extern float velocity_rms_max_mmps;

/* Public APIs */
float Vibration_CalculateRMS(const AccelSampleVal_t *samples);
VibrationStatus_t Vibration_Classify(float velocity_rms);
float Vibration_CalculateVelocityRMS(const AccelSampleVal_t *samples);
extern AccelSampleVal_t accel_samples[VIBRATION_BUFFER_COUNT][NUM_SAMPLES];
extern VibrationBufferInfo_t vib_buffer_info[VIBRATION_BUFFER_COUNT];

#endif
