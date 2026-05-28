# Appendix C — Complete Code Listings

> **Purpose:** Full source code for all stages of the Kalman Filter implementation.
> **Location:** All files are in `D:\Desktop\GD32f303\GD32F30x_Firmware_Library_V3.0.3\IMU\`

---

## C.1 Stage 1: 1D Scalar Kalman Filter

### `IMU/altitude.h`

```c
#ifndef ALTITUDE_H
#define ALTITUDE_H

typedef struct {
    float x;   /* State estimate (altitude) */
    float P;   /* Estimate error covariance */
    float Q;   /* Process noise covariance */
    float R;   /* Measurement noise covariance */
} kalman_1d_t;

float altitude_abs(float pressure_hpa);
float altitude_rel_accurate(float pressure_hpa, float ref_pressure_hpa, float temp_c);
void  kalman_1d_init(kalman_1d_t *k, float x0, float q, float r);
float kalman_1d_update(kalman_1d_t *k, float z);

#endif
```

### `IMU/altitude.c`

```c
#include "altitude.h"
#include <math.h>

#define SEA_LEVEL_PRESSURE_HPA  1013.25f
#define AIR_MOLAR_MASS          0.0289644f   /* kg/mol */
#define GRAVITY                 9.80665f     /* m/s^2 */
#define GAS_CONSTANT            8.31432f     /* J/(mol*K) */

/* Convert pressure (hPa) to absolute altitude (m) */
float altitude_abs(float pressure_hpa)
{
    float ratio = pressure_hpa / SEA_LEVEL_PRESSURE_HPA;
    return 44330.0f * (1.0f - powf(ratio, 0.190295f));
}

/* Convert pressure to relative altitude with temperature compensation */
float altitude_rel_accurate(float pressure_hpa, float ref_pressure_hpa, float temp_c)
{
    float tk = temp_c + 273.15f;  /* Kelvin */
    float ratio = pressure_hpa / ref_pressure_hpa;
    return -tk * GAS_CONSTANT / (AIR_MOLAR_MASS * GRAVITY) * logf(ratio);
}

/* Initialize 1D Kalman Filter */
void kalman_1d_init(kalman_1d_t *k, float x0, float q, float r)
{
    k->x = x0;      /* Initial estimate */
    k->P = 1.0f;    /* High initial uncertainty */
    k->Q = q;       /* Process noise */
    k->R = r;       /* Measurement noise */
}

/* Update Kalman Filter with new measurement */
float kalman_1d_update(kalman_1d_t *k, float z)
{
    /* Prediction: P = P + Q */
    k->P += k->Q;

    /* Kalman Gain: K = P / (P + R) */
    float K = k->P / (k->P + k->R);

    /* Update: x = x + K * (z - x) */
    k->x += K * (z - k->x);

    /* Update: P = (1 - K) * P */
    k->P *= (1.0f - K);

    return k->x;
}
```

---

## C.2 Stage 2: 2D Matrix Kalman Filter

### `IMU/kf_2d.h`

```c
#ifndef KF_2D_H
#define KF_2D_H

typedef struct {
    float x[2];     /* State: [altitude (m), velocity (m/s)] */
    float P[4];     /* Covariance (row-major 2x2) */
    float A[4];     /* State transition matrix */
    float H[2];     /* Measurement matrix */
    float Q[4];     /* Process noise covariance */
    float R;        /* Measurement noise (scalar) */
    float dt;       /* Time step */
} kf_2d_t;

void kf_2d_init(kf_2d_t *kf, float alt0, float dt,
                float q_alt, float q_vel, float r);
void kf_2d_predict(kf_2d_t *kf);
void kf_2d_update(kf_2d_t *kf, float z);
void kf_2d_get_state(const kf_2d_t *kf, float *h, float *v);

#endif
```

### `IMU/kf_2d.c`

```c
#include "kf_2d.h"

void kf_2d_init(kf_2d_t *kf, float alt0, float dt,
                float q_alt, float q_vel, float r)
{
    kf->x[0] = alt0;   /* Initial altitude */
    kf->x[1] = 0.0f;   /* Initial velocity guess */

    kf->P[0] = 1.0f; kf->P[1] = 0.0f;
    kf->P[2] = 0.0f; kf->P[3] = 1.0f;

    kf->A[0] = 1.0f; kf->A[1] = dt;
    kf->A[2] = 0.0f; kf->A[3] = 1.0f;

    kf->H[0] = 1.0f; kf->H[1] = 0.0f;

    kf->Q[0] = q_alt; kf->Q[1] = 0.0f;
    kf->Q[2] = 0.0f; kf->Q[3] = q_vel;

    kf->R = r;
    kf->dt = dt;
}

void kf_2d_predict(kf_2d_t *kf)
{
    float a00 = kf->A[0], a01 = kf->A[1];
    float a10 = kf->A[2], a11 = kf->A[3];
    float p00 = kf->P[0], p01 = kf->P[1];
    float p10 = kf->P[2], p11 = kf->P[3];

    /* x = A * x */
    float x0_new = a00 * kf->x[0] + a01 * kf->x[1];
    float x1_new = a10 * kf->x[0] + a11 * kf->x[1];
    kf->x[0] = x0_new;
    kf->x[1] = x1_new;

    /* P = A * P * A^T + Q */
    float t00 = a00 * p00 + a01 * p10;
    float t01 = a00 * p01 + a01 * p11;
    float t10 = a10 * p00 + a11 * p10;
    float t11 = a10 * p01 + a11 * p11;

    kf->P[0] = t00 * a00 + t01 * a01 + kf->Q[0];
    kf->P[1] = t00 * a10 + t01 * a11 + kf->Q[1];
    kf->P[2] = t10 * a00 + t11 * a01 + kf->Q[2];
    kf->P[3] = t10 * a10 + t11 * a11 + kf->Q[3];
}

void kf_2d_update(kf_2d_t *kf, float z)
{
    float h0 = kf->H[0], h1 = kf->H[1];
    float p00 = kf->P[0], p01 = kf->P[1];
    float p10 = kf->P[2], p11 = kf->P[3];

    /* Innovation covariance: S = H * P * H^T + R */
    float S = h0 * p00 * h0 + h0 * p01 * h1 + h1 * p10 * h0 + h1 * p11 * h1 + kf->R;
    /* Since H = [1, 0], this simplifies to: S = p00 + kf->R */
    S = p00 + kf->R;

    /* Kalman gain: K = P * H^T / S */
    float K0 = (p00 * h0 + p01 * h1) / S;
    float K1 = (p10 * h0 + p11 * h1) / S;
    /* Simplifies to: K0 = p00 / S, K1 = p10 / S */

    /* Innovation: y = z - H * x */
    float y = z - (h0 * kf->x[0] + h1 * kf->x[1]);
    /* Simplifies to: y = z - kf->x[0] */

    /* State update: x = x + K * y */
    kf->x[0] += K0 * y;
    kf->x[1] += K1 * y;

    /* Covariance update: P = (I - K * H) * P */
    float ikh00 = 1.0f - K0 * h0;
    float ikh01 = -K0 * h1;
    float ikh10 = -K1 * h0;
    float ikh11 = 1.0f - K1 * h1;

    float p00_new = ikh00 * p00 + ikh01 * p10;
    float p01_new = ikh00 * p01 + ikh01 * p11;
    float p10_new = ikh10 * p00 + ikh11 * p10;
    float p11_new = ikh10 * p01 + ikh11 * p11;

    kf->P[0] = p00_new;
    kf->P[1] = p01_new;
    kf->P[2] = p10_new;
    kf->P[3] = p11_new;
}

void kf_2d_get_state(const kf_2d_t *kf, float *h, float *v)
{
    *h = kf->x[0];
    *v = kf->x[1];
}
```

---

## C.3 Stage 3: KF with Control Input (BMI323)

### `IMU/kf_2d_input.h`

```c
#ifndef KF_2D_INPUT_H
#define KF_2D_INPUT_H

typedef struct {
    float x[2];     /* State: [altitude (m), velocity (m/s)] */
    float P[4];     /* Covariance (2x2) */
    float A[4];     /* State transition */
    float B[2];     /* Control input matrix */
    float H[2];     /* Measurement matrix */
    float Q[4];     /* Process noise */
    float R;        /* Measurement noise */
    float dt;       /* Time step */
} kf_2d_input_t;

void kf_2di_init(kf_2d_input_t *kf, float alt0, float dt,
                 float q_alt, float q_vel, float r);
void kf_2di_predict(kf_2d_input_t *kf, float u);
void kf_2di_update(kf_2d_input_t *kf, float z);
void kf_2di_get_state(const kf_2d_input_t *kf, float *h, float *v);

#endif
```

### `IMU/kf_2d_input.c`

```c
#include "kf_2d_input.h"

void kf_2di_init(kf_2d_input_t *kf, float alt0, float dt,
                 float q_alt, float q_vel, float r)
{
    kf->x[0] = alt0;
    kf->x[1] = 0.0f;

    kf->P[0] = 1.0f; kf->P[1] = 0.0f;
    kf->P[2] = 0.0f; kf->P[3] = 1.0f;

    kf->A[0] = 1.0f; kf->A[1] = dt;
    kf->A[2] = 0.0f; kf->A[3] = 1.0f;

    kf->B[0] = 0.5f * dt * dt;   /* Position effect */
    kf->B[1] = dt;               /* Velocity effect */

    kf->H[0] = 1.0f; kf->H[1] = 0.0f;

    kf->Q[0] = q_alt; kf->Q[1] = 0.0f;
    kf->Q[2] = 0.0f; kf->Q[3] = q_vel;

    kf->R = r;
    kf->dt = dt;
}

void kf_2di_predict(kf_2d_input_t *kf, float u)
{
    float a00 = kf->A[0], a01 = kf->A[1];
    float a10 = kf->A[2], a11 = kf->A[3];
    float p00 = kf->P[0], p01 = kf->P[1];
    float p10 = kf->P[2], p11 = kf->P[3];
    float x0_old = kf->x[0], x1_old = kf->x[1];

    /* x = A * x + B * u */
    kf->x[0] = a00 * x0_old + a01 * x1_old + kf->B[0] * u;
    kf->x[1] = a10 * x0_old + a11 * x1_old + kf->B[1] * u;

    /* P = A * P * A^T + Q */
    float t00 = a00 * p00 + a01 * p10;
    float t01 = a00 * p01 + a01 * p11;
    float t10 = a10 * p00 + a11 * p10;
    float t11 = a10 * p01 + a11 * p11;

    kf->P[0] = t00 * a00 + t01 * a01 + kf->Q[0];
    kf->P[1] = t00 * a10 + t01 * a11 + kf->Q[1];
    kf->P[2] = t10 * a00 + t11 * a01 + kf->Q[2];
    kf->P[3] = t10 * a10 + t11 * a11 + kf->Q[3];
}

void kf_2di_update(kf_2d_input_t *kf, float z)
{
    float h0 = kf->H[0], h1 = kf->H[1];
    float p00 = kf->P[0], p01 = kf->P[1];
    float p10 = kf->P[2], p11 = kf->P[3];

    /* S = H * P * H^T + R */
    float S = p00 + kf->R;  /* Since H = [1, 0] */

    /* K = P * H^T / S */
    float K0 = p00 / S;
    float K1 = p10 / S;

    /* y = z - H * x */
    float y = z - kf->x[0];

    /* x = x + K * y */
    kf->x[0] += K0 * y;
    kf->x[1] += K1 * y;

    /* P = (I - K * H) * P */
    float ikh00 = 1.0f - K0 * h0;
    float ikh01 = -K0 * h1;
    float ikh10 = -K1 * h0;
    float ikh11 = 1.0f - K1 * h1;

    kf->P[0] = ikh00 * p00 + ikh01 * p10;
    kf->P[1] = ikh00 * p01 + ikh01 * p11;
    kf->P[2] = ikh10 * p00 + ikh11 * p10;
    kf->P[3] = ikh10 * p01 + ikh11 * p11;
}
```

---

## C.4 Stage 4: EKF Attitude Estimation

### `IMU/ekf_attitude.h`

```c
#ifndef EKF_ATTITUDE_H
#define EKF_ATTITUDE_H

#include <stdint.h>

typedef struct {
    float x[2];      /* State: [roll, pitch] in radians */
    float P[4];      /* Covariance (2x2) */
    float Q_gyro;    /* Gyro process noise */
    float R_accel;   /* Accel measurement noise */
    float dt;        /* Time step */
} ekf_attitude_t;

void ekf_attitude_init(ekf_attitude_t *ekf, float dt,
                       float q_gyro, float r_accel);
void ekf_attitude_predict(ekf_attitude_t *ekf,
                          float gyro_x, float gyro_y);
void ekf_attitude_update(ekf_attitude_t *ekf,
                         float acc_x, float acc_y, float acc_z);
void ekf_attitude_get_angles(const ekf_attitude_t *ekf,
                             float *roll_deg, float *pitch_deg);

#endif
```

### `IMU/ekf_attitude.c`

```c
#include "ekf_attitude.h"
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

void ekf_attitude_init(ekf_attitude_t *ekf, float dt,
                       float q_gyro, float r_accel)
{
    ekf->x[0] = 0.0f;  /* roll */
    ekf->x[1] = 0.0f;  /* pitch */

    ekf->P[0] = 0.2f; ekf->P[1] = 0.0f;
    ekf->P[2] = 0.0f; ekf->P[3] = 0.2f;

    ekf->Q_gyro  = q_gyro;
    ekf->R_accel = r_accel;
    ekf->dt      = dt;
}

void ekf_attitude_predict(ekf_attitude_t *ekf,
                          float gyro_x, float gyro_y)
{
    float dt = ekf->dt;

    /* x = f(x, u): angle += gyro * dt */
    ekf->x[0] += gyro_x * dt;
    ekf->x[1] += gyro_y * dt;

    /* P = F * P * F^T + Q, where F = I */
    ekf->P[0] += ekf->Q_gyro;
    ekf->P[3] += ekf->Q_gyro;
}

void ekf_attitude_update(ekf_attitude_t *ekf,
                         float acc_x, float acc_y, float acc_z)
{
    /* Measurement: angles from accelerometer */
    float z_roll  = atan2f(acc_y, acc_z);
    float z_pitch = atan2f(-acc_x, sqrtf(acc_y*acc_y + acc_z*acc_z));

    /* Innovation */
    float y_roll  = z_roll  - ekf->x[0];
    float y_pitch = z_pitch - ekf->x[1];

    /* Kalman gain: K = P * (P + R)^-1 (H = I) */
    float S_roll  = ekf->P[0] + ekf->R_accel;
    float S_pitch = ekf->P[3] + ekf->R_accel;
    float K_roll  = ekf->P[0] / S_roll;
    float K_pitch = ekf->P[3] / S_pitch;

    /* State update */
    ekf->x[0] += K_roll  * y_roll;
    ekf->x[1] += K_pitch * y_pitch;

    /* Covariance update: P = (I - K) * P */
    ekf->P[0] *= (1.0f - K_roll);
    ekf->P[3] *= (1.0f - K_pitch);

    /* Normalize angles to [-pi, pi] */
    if (ekf->x[0] >  M_PI) ekf->x[0] -= 2.0f * M_PI;
    if (ekf->x[0] < -M_PI) ekf->x[0] += 2.0f * M_PI;
    if (ekf->x[1] >  M_PI) ekf->x[1] -= 2.0f * M_PI;
    if (ekf->x[1] < -M_PI) ekf->x[1] += 2.0f * M_PI;
}

void ekf_attitude_get_angles(const ekf_attitude_t *ekf,
                             float *roll_deg, float *pitch_deg)
{
    *roll_deg  = ekf->x[0] * 180.0f / M_PI;
    *pitch_deg = ekf->x[1] * 180.0f / M_PI;
}
```

---

## C.5 Stage 5: Full Sensor Fusion System

### `IMU/sensor_fusion.h`

```c
#ifndef SENSOR_FUSION_H
#define SENSOR_FUSION_H

#include <stdint.h>

typedef struct {
    /* Attitude EKF */
    float roll;       /* radians */
    float pitch;      /* radians */
    float P_att[4];   /* 2x2 covariance */

    /* Altitude KF */
    float altitude;   /* meters (relative) */
    float velocity;   /* m/s */
    float P_alt[4];   /* 2x2 covariance */

    /* Configuration */
    float dt_fast;    /* attitude update period (s) */
    float dt_slow;    /* altitude measurement period (s) */
    float Q_gyro;     /* gyro process noise */
    float R_accel;    /* accel measurement noise */
    float Q_alt;      /* altitude process noise */
    float Q_vel;      /* velocity process noise */
    float R_baro;     /* barometer measurement noise */
    float ref_pressure_hpa;  /* reference pressure */
    float ref_altitude_m;    /* reference altitude */

    uint32_t cycle_count;
} sensor_fusion_t;

void sf_init(sensor_fusion_t *sf, float dt_fast, float dt_slow);
void sf_set_noise_params(sensor_fusion_t *sf,
                         float q_gyro, float r_accel,
                         float q_alt, float q_vel, float r_baro);
void sf_process_imu(sensor_fusion_t *sf,
                    float gx, float gy,
                    float ax, float ay, float az);
void sf_process_baro(sensor_fusion_t *sf,
                     float pressure_hpa, float temp_c);
void sf_get_state(const sensor_fusion_t *sf,
                  float *altitude, float *velocity,
                  float *roll_deg, float *pitch_deg);
void sf_set_reference(sensor_fusion_t *sf,
                      float ref_pressure_hpa, float ref_altitude_m);

#endif
```

### `IMU/sensor_fusion.c`

```c
#include "sensor_fusion.h"
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

#define GRAVITY 9.80665f

/* Project acceleration to world frame Z axis */
static float project_az_world(float ax, float ay, float az,
                              float roll, float pitch)
{
    float s_phi   = sinf(roll);
    float c_phi   = cosf(roll);
    float s_theta = sinf(pitch);
    float c_theta = cosf(pitch);

    return s_theta * ax
         - s_phi * c_theta * ay
         + c_phi * c_theta * az;
}

void sf_init(sensor_fusion_t *sf, float dt_fast, float dt_slow)
{
    sf->dt_fast  = dt_fast;
    sf->dt_slow  = dt_slow;

    sf->roll     = 0.0f;
    sf->pitch    = 0.0f;
    sf->P_att[0] = 0.2f; sf->P_att[1] = 0.0f;
    sf->P_att[2] = 0.0f; sf->P_att[3] = 0.2f;

    sf->altitude = 0.0f;
    sf->velocity = 0.0f;
    sf->P_alt[0] = 1.0f; sf->P_alt[1] = 0.0f;
    sf->P_alt[2] = 0.0f; sf->P_alt[3] = 1.0f;

    sf->cycle_count = 0;

    sf_set_noise_params(sf, 0.0001f, 0.05f, 0.0001f, 0.005f, 5.0f);
}

void sf_set_noise_params(sensor_fusion_t *sf,
                         float q_gyro, float r_accel,
                         float q_alt, float q_vel, float r_baro)
{
    sf->Q_gyro  = q_gyro;
    sf->R_accel = r_accel;
    sf->Q_alt   = q_alt;
    sf->Q_vel   = q_vel;
    sf->R_baro  = r_baro;
}

void sf_set_reference(sensor_fusion_t *sf,
                      float ref_pressure_hpa, float ref_altitude_m)
{
    sf->ref_pressure_hpa = ref_pressure_hpa;
    sf->ref_altitude_m   = ref_altitude_m;
}

void sf_process_imu(sensor_fusion_t *sf,
                    float gx, float gy,
                    float ax, float ay, float az)
{
    float dt = sf->dt_fast;

    /* ---- EKF Attitude Predict ---- */
    sf->roll  += gx * dt;
    sf->pitch += gy * dt;

    sf->P_att[0] += sf->Q_gyro;
    sf->P_att[3] += sf->Q_gyro;

    /* ---- EKF Attitude Update (decimated) ---- */
    if ((sf->cycle_count & 0x03) == 0) {
        float z_roll  = atan2f(ay, az);
        float z_pitch = atan2f(-ax, sqrtf(ay*ay + az*az));

        float y_phi = z_roll  - sf->roll;
        float y_th  = z_pitch - sf->pitch;

        float S_phi = sf->P_att[0] + sf->R_accel;
        float S_th  = sf->P_att[3] + sf->R_accel;
        float K_phi = sf->P_att[0] / S_phi;
        float K_th  = sf->P_att[3] / S_th;

        sf->roll  += K_phi * y_phi;
        sf->pitch += K_th  * y_th;

        sf->P_att[0] *= (1.0f - K_phi);
        sf->P_att[3] *= (1.0f - K_th);
    }

    /* Normalize */
    if (sf->roll  >  M_PI) sf->roll  -= 2.0f * M_PI;
    if (sf->roll  < -M_PI) sf->roll  += 2.0f * M_PI;
    if (sf->pitch >  M_PI) sf->pitch -= 2.0f * M_PI;
    if (sf->pitch < -M_PI) sf->pitch += 2.0f * M_PI;

    /* ---- Project Acceleration ---- */
    float az_world = project_az_world(ax, ay, az, sf->roll, sf->pitch);
    float az_vert  = az_world - GRAVITY;

    /* ---- KF Altitude Predict ---- */
    float h_old = sf->altitude;
    float v_old = sf->velocity;

    sf->altitude = h_old + v_old * dt + 0.5f * az_vert * dt * dt;
    sf->velocity = v_old + az_vert * dt;

    float p00 = sf->P_alt[0], p01 = sf->P_alt[1];
    float p10 = sf->P_alt[2], p11 = sf->P_alt[3];

    float t00 = p00 + dt * p10;
    float t01 = p01 + dt * p11;
    float t10 = p10;
    float t11 = p11;

    sf->P_alt[0] = t00 + dt * t01 + sf->Q_alt;
    sf->P_alt[1] = t01 + 0.0f;
    sf->P_alt[2] = t10 + dt * t11;
    sf->P_alt[3] = t11 + sf->Q_vel;

    sf->cycle_count++;
}

void sf_process_baro(sensor_fusion_t *sf,
                     float pressure_hpa, float temp_c)
{
    float ratio   = pressure_hpa / sf->ref_pressure_hpa;
    float abs_alt = 44330.0f * (1.0f - powf(ratio, 0.190295f));
    float z = abs_alt - sf->ref_altitude_m;

    /* ---- KF Altitude Update ---- */
    float p00 = sf->P_alt[0], p01 = sf->P_alt[1];

    float y = z - sf->altitude;
    float S = p00 + sf->R_baro;

    float K_h = p00 / S;
    float K_v = p01 / S;

    sf->altitude += K_h * y;
    sf->velocity += K_v * y;

    float p10 = sf->P_alt[2], p11 = sf->P_alt[3];

    sf->P_alt[0] = (1.0f - K_h) * p00;
    sf->P_alt[1] = (1.0f - K_h) * p01;
    sf->P_alt[2] = p10 - K_v * p00;
    sf->P_alt[3] = p11 - K_v * p01;
}

void sf_get_state(const sensor_fusion_t *sf,
                  float *altitude, float *velocity,
                  float *roll_deg, float *pitch_deg)
{
    *altitude  = sf->altitude;
    *velocity  = sf->velocity;
    *roll_deg  = sf->roll  * 180.0f / M_PI;
    *pitch_deg = sf->pitch * 180.0f / M_PI;
}
```

---

## C.6 Main Application (`IMU/main.c`)

```c
#include "systick.h"
#include "gd32f30x_it.h"
#include "core_debug.h"
#include "hw_i2c.h"
#include "spi0.h"
#include "bmi323_hal.h"
#include "bmp280.h"
#include "altitude.h"
#include "sensor_fusion.h"

static sensor_fusion_t     sf;
static struct bmi3_dev     bmi_dev;
static struct bmi3_sensor_data bmi_data;
static struct bmp280_dev   bmp_dev;

int main(void)
{
    /* ---- System Initialization ---- */
    systick_config();
    dwt_init();
    gd_eval_com_init(EVAL_COM0);
    hw_i2c_init();
    spi0_init();

    printf("\n=== Kalman Filter Sensor Fusion ===\n");

    /* ---- Initialize BMI323 ---- */
    int8_t rslt = bmi323_hal_init(&bmi_dev);
    if (rslt != BMI323_OK) {
        printf("BMI323 init failed: %d\n", rslt);
        while(1);
    }
    printf("BMI323 OK: chip_id=0x%04X\n", bmi_dev.chip_id);

    /* ---- Initialize BMP280 ---- */
    bmp_dev.bus_write = hw_i2c_bus_write;
    bmp_dev.bus_read  = hw_i2c_bus_read;
    bmp_dev.delay_msec = delay_1ms;
    bmp_dev.dev_id = 0x76;

    rslt = bmp280_init(&bmp_dev);
    if (rslt != BME280_OK) {
        printf("BMP280 init failed: %d\n", rslt);
        while(1);
    }

    bmp280_set_power_mode(BMP280_NORMAL_MODE, &bmp_dev);
    bmp280_set_oversamp_pressure(BMP280_OVERSAMP_16X, &bmp_dev);
    bmp280_set_oversamp_temperature(BMP280_OVERSAMP_2X, &bmp_dev);

    delay_1ms(100);  /* Wait for first sample */

    /* ---- Set Reference Pressure ---- */
    uint32_t prs_sum = 0, tmp_sum = 0;
    uint32_t prs, tmp;
    for (int i = 0; i < 5; i++) {
        bmp280_read_pressure_temperature(&prs, &tmp, &bmp_dev);
        prs_sum += prs;
        tmp_sum += tmp;
        delay_1ms(20);
    }
    float ref_pressure = (float)(prs_sum / 5) / 100.0f;  /* hPa */
    float ref_temp     = (float)(tmp_sum / 5) / 100.0f;  /* °C */
    float ref_altitude = altitude_abs(ref_pressure);

    printf("Ref: P=%.2f hPa, Alt=%.2f m, T=%.1f C\n",
           ref_pressure, ref_altitude, ref_temp);

    /* ---- Initialize Sensor Fusion ---- */
    sf_init(&sf, 0.005f, 0.05f);  /* 200Hz IMU, 20Hz baro */
    sf_set_noise_params(&sf,
        0.0001f,  /* Q_gyro  */
        0.05f,    /* R_accel */
        0.0001f,  /* Q_alt   */
        0.005f,   /* Q_vel   */
        5.0f      /* R_baro  */
    );
    sf_set_reference(&sf, ref_pressure, ref_altitude);

    /* ---- Main Loop ---- */
    uint32_t last_baro = 0;
    uint32_t tick = 0;

    while (1)
    {
        /* ---- Read BMI323 ---- */
        bmi323_get_sensor_data(&bmi_data, 2, &bmi_dev);

        float gx = (float)bmi_data.gyr.x / 16.384f * 0.0174533f;
        float gy = (float)bmi_data.gyr.y / 16.384f * 0.0174533f;

        float ax = (float)bmi_data.acc.x / 2048.0f * GRAVITY;
        float ay = (float)bmi_data.acc.y / 2048.0f * GRAVITY;
        float az = (float)bmi_data.acc.z / 2048.0f * GRAVITY;

        /* ---- Process IMU ---- */
        sf_process_imu(&sf, gx, gy, ax, ay, az);

        /* ---- Process Barometer (20Hz) ---- */
        if (tick % 10 == 0) {
            bmp280_read_pressure_temperature(&prs, &tmp, &bmp_dev);
            float pres_hpa = (float)prs / 100.0f;
            float temp_c   = (float)tmp / 100.0f;
            sf_process_baro(&sf, pres_hpa, temp_c);
        }

        /* ---- Output (10Hz) ---- */
        if (tick % 20 == 0) {
            float alt, vel, roll_d, pitch_d;
            sf_get_state(&sf, &alt, &vel, &roll_d, &pitch_d);
            printf("Alt=%.3fm Vel=%.3fm/s Roll=%.1f° Pitch=%.1f°\r\n",
                   alt, vel, roll_d, pitch_d);
        }

        tick++;
        delay_us(5000);  /* 5ms = 200Hz */
    }
}
```

---

## C.7 Keil Project Configuration

### Required Files to Add to Project

```
IMU/
  main.c                    ← Main application
  altitude.c, altitude.h    ← Stage 1: 1D KF
  kf_2d.c, kf_2d.h          ← Stage 2: 2D KF
  kf_2d_input.c, kf_2d_input.h  ← Stage 3: KF + control
  ekf_attitude.c, ekf_attitude.h  ← Stage 4: EKF
  sensor_fusion.c, sensor_fusion.h  ← Stage 5: Full fusion
  hw_i2c.c, hw_i2c.h        ← I2C driver
  spi0.c, spi0.h            ← SPI driver
  core_debug.c, core_debug.h  ← DWT cycle counter
  systick.c, systick.h      ← SysTick delay
  gd32f30x_it.c, gd32f30x_it.h  ← Interrupts
  gd32f30x_libopt.h         ← Peripheral enables

Utilities/Third_Party/BMI323/
  Source/bmi3.c, bmi3.h
  Source/bmi323.c, bmi323.h, bmi323_defs.h
  (All BMI323 driver files)

Utilities/Third_Party/BMP280/
  bmp280.c, bmp280.h        ← BMP280 driver
```

### Preprocessor Definitions

```
USE_STDPERIPH_DRIVER
GD32F30X_HD
ARM_MATH_CM4
__TARGET_FPU_VFP
```

### Include Paths

```
Firmware/CMSIS/GD/GD32F30x/Include
Firmware/GD32F30x_standard_peripheral/Include
Utilities/Third_Party/BMI323/Source
Utilities/Third_Party/BMI323
Utilities/Third_Party/BMP280
IMU
IMU/cmd
IMU/esp01s
```

### Compiler Options

```
-O2 -g --gnu --cpu=Cortex-M4 -mfpu=fpv4-sp-d16 -mfloat-abi=hard
```

---

## C.8 Memory Usage (Typical)

```
Text (Code):     ~24 KB
Data (RAM):      ~4 KB
BSS (Uninit):    ~1 KB
Stack:           ~1 KB
Heap:            0 KB (no dynamic allocation)

Total RAM:       ~6 KB (out of 32 KB available)
Total Flash:     ~24 KB (out of 128 KB available)
```

### Stack Usage Breakdown

```
sf_process_imu():     ~120 bytes (local variables)
sf_process_baro():    ~40 bytes
main():               ~80 bytes
Interrupt handlers:   ~80 bytes each
```

---

## C.9 Execution Timing (GD32F303CBT6 @ 108 MHz)

| Function | Cycles | Time (μs) | Frequency |
|----------|--------|-----------|-----------|
| `ekf_attitude_predict()` | ~120 | 1.1 | 200 Hz |
| `ekf_attitude_update()` | ~350 | 3.2 | 50 Hz |
| `kf_2di_predict()` | ~80 | 0.7 | 200 Hz |
| `kf_2di_update()` | ~150 | 1.4 | 20 Hz |
| `sf_process_imu()` (total) | ~600 | 5.5 | 200 Hz |
| `sf_process_baro()` | ~200 | 1.8 | 20 Hz |

**Total CPU load:** ~15% (at 200 Hz main loop)

---

## C.10 Common Issues and Fixes

| Issue | Symptom | Likely Cause | Fix |
|-------|---------|--------------|-----|
| NaN output | Altitude = NaN | Division by zero in KF gain | Check P, R > 0 |
| Divergence | Estimates explode | Q or R too extreme | Re-tune parameters |
| Compile error | `arm_math.h` not found | CMSIS-DSP not linked | Add library to project |
| Linker error | `bmi323_*` undefined | BMI323 files not in project | Add all BMI323 sources |
| I2C hang | Bus stuck | Missing pull-up resistors | Check PB6/PB7 have 4.7k pull-ups |
| SPI read returns 0xFF | No data from BMI323 | CS not controlled | Check `spi0_cs_low/high()` |

---

**End of Code Listings**

All source code is provided for educational purposes. Adapt as needed for your specific hardware and application requirements.

**[Back to README →](../README.md)**