#pragma once
#include "bmp280.h"
#include <stdint.h>

typedef struct {
    struct bmp280_t dev;
    float ref_pressure_hpa;
    float ref_altitude_m;
    uint8_t initialized;
} bmp280_hal_t;

int8_t bmp280_hal_init(bmp280_hal_t *ctx);
int8_t bmp280_hal_init_fusion(bmp280_hal_t *ctx);
int8_t bmp280_hal_read(bmp280_hal_t *ctx, float *pressure_hpa, float *temp_c);
int8_t bmp280_hal_read_status(bmp280_hal_t *ctx, uint8_t *status);
int8_t bmp280_hal_set_ref(bmp280_hal_t *ctx);
