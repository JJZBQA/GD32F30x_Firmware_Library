#include "altitude.h"
#include <math.h>

float altitude_abs(float pressure_hpa)
{
    float ratio = pressure_hpa / SEA_LEVEL_PRESSURE_HPA;
    return 44330.0f * (1.0f - powf(ratio, 0.190295f));
}

float altitude_rel_accurate(float pressure_hpa, float ref_pressure_hpa, float temp_c)
{
    float tk = temp_c + 273.15f;
    float ratio = pressure_hpa / ref_pressure_hpa;
    return -tk * GAS_CONSTANT / (AIR_MOLAR_MASS * GRAVITY) * logf(ratio);
}

void kalman_1d_init(kalman_1d_t *k, float x0, float q, float r)
{
    k->x = x0;
    k->P = 1.0f;
    k->Q = q;
    k->R = r;
}

float kalman_1d_update(kalman_1d_t *k, float z)
{
    k->P += k->Q;
    float K = k->P / (k->P + k->R);
    k->x += K * (z - k->x);
    k->P *= (1.0f - K);
    return k->x;
}