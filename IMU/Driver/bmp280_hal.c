#include "gd32f30x.h"
#include "board/board.h"
#include "spi0.h"
#include "systick.h"
#include "altitude.h"
#include <stdio.h>
#include "bmp280_hal.h"
#include "ch.h"

#undef ERROR
#undef SUCCESS

static void bmp280_delay(u16 ms)
{
    chThdSleepMilliseconds(ms);
}

static s8 bmp280_spi_read(u8 dev_addr, u8 reg_addr, u8 *data, u8 len)
{
    (void)dev_addr;
    spi0_lock_bus();
    gpio_bit_reset(BMP280_CS_PORT, BMP280_CS_PIN);
    spi0_tx_rx_byte((reg_addr & 0x7F) | 0x80);
    for (u8 i = 0; i < len; i++) {
        data[i] = spi0_tx_rx_byte(0x00);
    }
    gpio_bit_set(BMP280_CS_PORT, BMP280_CS_PIN);
    spi0_unlock_bus();
    return 0;
}

static s8 bmp280_spi_write(u8 dev_addr, u8 reg_addr, u8 *data, u8 len)
{
    (void)dev_addr;
    spi0_lock_bus();
    gpio_bit_reset(BMP280_CS_PORT, BMP280_CS_PIN);
    spi0_tx_rx_byte(reg_addr & 0x7F);
    for (u8 i = 0; i < len; i++) {
        spi0_tx_rx_byte(data[i]);
    }
    gpio_bit_set(BMP280_CS_PORT, BMP280_CS_PIN);
    spi0_unlock_bus();
    return 0;
}

int8_t bmp280_hal_init(bmp280_hal_t *ctx)
{
    rcu_periph_clock_enable(RCU_GPIOA);

    gpio_init(BMP280_CS_PORT, GPIO_MODE_OUT_PP, GPIO_OSPEED_50MHZ, BMP280_CS_PIN);
    gpio_bit_set(BMP280_CS_PORT, BMP280_CS_PIN);

    ctx->dev.dev_addr = 0;
    ctx->dev.bus_write = bmp280_spi_write;
    ctx->dev.bus_read = bmp280_spi_read;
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

    printf("[BMP280] OK chip_id=0x%02X (SPI, CS=PA8)\r\n", ctx->dev.chip_id);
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

int8_t bmp280_hal_init_fusion(bmp280_hal_t *ctx)
{
    rcu_periph_clock_enable(RCU_GPIOA);

    gpio_init(BMP280_CS_PORT, GPIO_MODE_OUT_PP, GPIO_OSPEED_50MHZ, BMP280_CS_PIN);
    gpio_bit_set(BMP280_CS_PORT, BMP280_CS_PIN);

    ctx->dev.dev_addr = 0;
    ctx->dev.bus_write = bmp280_spi_write;
    ctx->dev.bus_read = bmp280_spi_read;
    ctx->dev.delay_msec = bmp280_delay;

    if (bmp280_init(&ctx->dev) != 0) {
        printf("[BMP280] init failed\r\n");
        ctx->initialized = 0;
        return -1;
    }

    bmp280_set_work_mode(BMP280_ULTRA_HIGH_RESOLUTION_MODE);
    bmp280_set_filter(BMP280_FILTER_COEFF_16);
    bmp280_set_standby_durn(0x00);
    bmp280_set_power_mode(BMP280_NORMAL_MODE);

    ctx->ref_pressure_hpa = 0.0f;
    ctx->ref_altitude_m = 0.0f;
    ctx->initialized = 1;

    printf("[BMP280] OK chip_id=0x%02X (SPI, CS=PA8, standby=0.5ms)\r\n", ctx->dev.chip_id);
    return 0;
}

int8_t bmp280_hal_read_status(bmp280_hal_t *ctx, uint8_t *status)
{
    (void)ctx;
    spi0_lock_bus();
    gpio_bit_reset(BMP280_CS_PORT, BMP280_CS_PIN);
    spi0_tx_rx_byte(BMP280_STAT_REG | 0x80);
    *status = spi0_tx_rx_byte(0x00);
    gpio_bit_set(BMP280_CS_PORT, BMP280_CS_PIN);
    spi0_unlock_bus();
    return 0;
}
