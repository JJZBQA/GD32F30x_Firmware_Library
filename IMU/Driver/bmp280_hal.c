#include "gd32f30x.h"
#include "hw_i2c.h"
#include "systick.h"
#include "altitude.h"
#include <stdio.h>
#include "bmp280_hal.h"

#undef ERROR
#undef SUCCESS

static void bmp280_delay(u16 ms)
{
    delay_1ms(ms);
}

int8_t bmp280_hal_init(bmp280_hal_t *ctx, uint8_t i2c_addr)
{
    hw_i2c_init();

    ctx->dev.dev_addr = i2c_addr;
    ctx->dev.bus_write = hw_i2c_bus_write;
    ctx->dev.bus_read = hw_i2c_bus_read;
    ctx->dev.delay_msec = bmp280_delay;

    if (bmp280_init(&ctx->dev) != 0) {
        printf("[BMP280] init failed\r\n");
        ctx->initialized = 0;
        return -1;
    }

    bmp280_set_work_mode(BMP280_ULTRA_HIGH_RESOLUTION_MODE);
    bmp280_set_filter(BMP280_FILTER_COEFF_16);
    bmp280_set_standby_durn(BMP280_STANDBY_TIME_125_MS);
    bmp280_set_power_mode(BMP280_NORMAL_MODE);

    ctx->ref_pressure_hpa = 0.0f;
    ctx->ref_altitude_m = 0.0f;
    ctx->initialized = 1;

    printf("[BMP280] OK chip_id=0x%02X addr=0x%02X\r\n", ctx->dev.chip_id, i2c_addr);
    return 0;
}

int8_t bmp280_hal_read(bmp280_hal_t *ctx, float *pressure_hpa, float *temp_c)
{
    if (!ctx->initialized) return -1;

    s32 t_raw;
    u32 p_raw;

    if (bmp280_read_pressure_temperature(&p_raw, &t_raw) != 0) {
        return -1;
    }

    *pressure_hpa = (float)p_raw / 100.0f;
    *temp_c = (float)t_raw / 100.0f;
    return 0;
}

int8_t bmp280_hal_set_ref(bmp280_hal_t *ctx)
{
    float p, t;
    if (bmp280_hal_read(ctx, &p, &t) != 0) return -1;

    ctx->ref_pressure_hpa = p;
    ctx->ref_altitude_m = altitude_abs(p);
    return 0;
}
