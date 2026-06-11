#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "ch.h"

#define ESKF_DT                   0.005f
#define ESKF_LOOP_MS              5
#define ESKF_BARO_PERIOD_LOOPS    10
#define ESKF_CALIB_BARO_DIV       10
#define ESKF_CALIB_SAMPLES        400
#define ESKF_CALIB_DISCARD        80

#define ESKF_ACC_RANGE            4.0f
#define ESKF_GYR_RANGE            500.0f

#define GYR_NOISE_STD             0.05f
#define ACC_NOISE_STD             1.47f
#define BARO_NOISE_STD            0.5f
#define BIAS_RW_STD               0.001f
#define ACC_MAG_THRESHOLD         0.15f

#define STATIC_AZ_THRESH          0.2f
#define STATIC_GYR_THRESH         0.05f
#define STATIC_COUNT_THRESH       40

#define BARO_SCALE                44330.0f
#define BARO_EXPONENT             0.190295f
#define SEA_LEVEL_PRESSURE_HPA    1013.25f
#define RAD_TO_DEG                57.29578f
#define G_STANDARD                9.80665f

typedef struct {
    float roll_deg, pitch_deg, yaw_deg;
    float tilt_deg;
    float q[4];
    float acc_x, acc_y, acc_z;
    float gyr_x, gyr_y, gyr_z;
    float altitude;
    float altitude_rel;
    float vz;
    float a_bias;
    float az_earth;
    float pressure_hpa;
    float temperature_c;
    float g_ref;
    bool is_static;
    bool baro_updated;
    uint32_t loop_us;
} fusion_output_t;

extern fusion_output_t g_fusion_out;
extern mutex_t g_fusion_mtx;

void sensor_fusion_eskf_thread(void *arg);
void fusion_eskf_request_calibrate(void);

float pressure_to_altitude(float pres_hpa, float p_ref_hpa);
