#pragma once
#include <stdint.h>
#include <stdbool.h>

#define FUSION_LOOP_MS          5
#define FUSION_DT               0.005f
#define FUSION_CALIB_SAMPLES    200

#define FUSION_ACC_RANGE        4.0f
#define FUSION_GYR_RANGE        500.0f

#define ACC_NOISE_BASE          0.15f
#define GYR_NOISE_STD           0.05f
#define ACC_MAG_THRESHOLD       0.15f
#define GYR_MAG_SQ_THRESH       9.0f

#define STATIC_AZ_THRESH        0.2f
#define STATIC_GYRO_THRESH      0.05f
#define STATIC_COUNT_THRESH     20

#define COMPL_K1                0.40f
#define COMPL_K2                0.08f
#define COMPL_K3                0.01f

#define FUSION_CALIB_DISCARD     40
#define ACC_NOISE_SCALE          3.0f
#define STATIC_VZ_DECAY          0.98f
#define STATIC_VZ_DEADBAND       0.001f
#define BARO_SCALE               44330.0f
#define BARO_EXPONENT            0.190295f
#define RAD_TO_DEG               57.29578f
#define G_STANDARD               9.80665f
#define QUAT_ROT_COEFF           2.0f

typedef struct {
    float roll_rad;
    float pitch_rad;
    float yaw_rad;
    float tilt_deg;
    float tilt_cos;
    float az_linear;
    float g_ref;
    float z_est;
    float v_z;
    float a_bias;
    float z_baro;
    bool  is_static;
    bool  baro_updated;
    float acc_x, acc_y, acc_z;
    float gyr_x, gyr_y, gyr_z;
} fusion_output_t;

void sensor_fusion_thread(void *arg);
const fusion_output_t *sensor_fusion_get_output(void);