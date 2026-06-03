#pragma once
#include <stdint.h>
#include <stdbool.h>

typedef struct {
    float q[4];
    float P[4][4];
    float R[3][3];
    float gyro_bias[3];
    float gyro_noise_std;
    float acc_noise_std;
    bool initialized;
} attitude_ekf_t;

void attitude_ekf_init(attitude_ekf_t *ekf);
void attitude_ekf_set_gyro_bias(attitude_ekf_t *ekf, float bx, float by, float bz);
void attitude_ekf_predict(attitude_ekf_t *ekf, float gx, float gy, float gz, float dt);
int  attitude_ekf_update_acc(attitude_ekf_t *ekf, float ax, float ay, float az);
int  attitude_ekf_update_acc_adaptive(attitude_ekf_t *ekf,
         float ax, float ay, float az, float acc_noise_std);
void attitude_ekf_get_euler(const attitude_ekf_t *ekf, float *roll, float *pitch, float *yaw);
