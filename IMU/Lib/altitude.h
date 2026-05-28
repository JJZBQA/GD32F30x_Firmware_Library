#pragma once
#include "gd32f30x.h"

#define SEA_LEVEL_PRESSURE_HPA  1013.25f
#define AIR_MOLAR_MASS          0.0289644f
#define GRAVITY                 9.80665f
#define GAS_CONSTANT            8.31432f

/* Barometric altitude: h = 44330 * (1 - (P/P0)^(1/5.255)) */
float altitude_abs(float pressure_hpa);

/* Temperature-compensated relative altitude:
 * h_rel = -(t+273.15) * R*T/(M*g) * ln(P/P_ref) */
float altitude_rel_accurate(float pressure_hpa, float ref_pressure_hpa, float temp_c);

/* 1D Kalman filter */
typedef struct {
    float x;
    float P;
    float Q;
    float R;
} kalman_1d_t;

void   kalman_1d_init(kalman_1d_t *k, float x0, float q, float r);
float  kalman_1d_update(kalman_1d_t *k, float z);