#pragma once
#include "ch.h"

typedef struct
{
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
} imu_output_t;

extern THD_WORKING_AREA(wa_imu_print, 2048);

void imu_print_thread(void *arg);
