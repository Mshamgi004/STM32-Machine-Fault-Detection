#ifndef VIBRATION_H
#define VIBRATION_H

#include <stdint.h>
#include "lis3dsh.h"

/* Vibration thresholds */
#define VIBRATION_ABNORMAL_THRESHOLD    0.1f
#define VIBRATION_CRITICAL_THRESHOLD    0.8f
#define VIBRATION_BUFFER_COUNT          2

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
    VibrationStatus_t status;
} VibrationData_t;

/* RMS variables */
extern float rms_x_g;
extern float rms_y_g;
extern float rms_z_g;
extern float rms_3d_g;

/* Public APIs */
float Vibration_CalculateRMS(const AccelSampleVal_t *samples);
VibrationStatus_t Vibration_Classify(float rms_value);

#endif
