#pragma once
#include <stdint.h>
#include <stdbool.h>

#define ESKF_DIM 6

typedef struct {
    float q[4];
    float z;
    float vz;
    float a_bias;
    float P[ESKF_DIM][ESKF_DIM];
    float gyro_bias[3];
    float gyro_noise;
    float acc_noise;
    float baro_noise;
    float bias_rw;
    float g_ref;
    bool initialized;
} attitude_eskf_t;

void eskf_init(attitude_eskf_t *f);
void eskf_set_gyro_bias(attitude_eskf_t *f, float bx, float by, float bz);

void eskf_predict(attitude_eskf_t *f,
    float gx, float gy, float gz,
    float ax, float ay, float az, float dt);

void eskf_update_accel(attitude_eskf_t *f,
    float ax, float ay, float az, float R);

void eskf_update_baro(attitude_eskf_t *f, float z_baro, float R);
void eskf_update_zupt(attitude_eskf_t *f, float R_noise);

void eskf_get_euler(const attitude_eskf_t *f,
    float *roll, float *pitch, float *yaw);

float eskf_get_tilt(const attitude_eskf_t *f);

float eskf_get_az_earth(const attitude_eskf_t *f,
    float ax, float ay, float az);
