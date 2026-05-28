/*!
    \file    main.c
    \brief   BMP280 + hardware I2C + altitude + Kalman filter
*/

#include "gd32f30x.h"
#include "systick.h"
#include "core_debug.h"
#include "gd32f303CB_eval.h"
#include "hw_i2c.h"
#include "altitude.h"
#include <stdio.h>
#include "bmp280.h"

/* Kalman filter tuning
 * Q (process noise) - smaller = smoother/slower  (0.01=fast, 0.0001=slow)
 * R (measurement noise) - larger = smoother/slower  (0.5=fast, 5.0=slow)
 * Try: Q=0.0005, R=3.0  or  Q=0.0001, R=5.0  or  Q=0.001, R=1.0
 */
#define KALMAN_Q  0.0001f
#define KALMAN_R  5.0f

static void delay_ms(u16 ms)
{
    delay_1ms((uint32_t)ms);
}

static struct bmp280_t bmp280;
static kalman_1d_t kalman_alt;
static float ref_pressure_hpa = 0.0f;
static float ref_altitude_m  = 0.0f;

int main(void)
{
    uint8_t found_count = 0;
    uint8_t found_list[127];
    uint8_t bmp280_addr = 0;

    systick_config();
    dwt_init();
    gd_eval_com_init(EVAL_COM0);

    printf("\r\n========================================\r\n");
    printf("  BMP280 Altitude + Kalman Filter\r\n");
    printf("  I2C0: PB6(SCL) PB7(SDA) @ %u kHz\r\n", HW_I2C_SPEED / 1000U);
    printf("========================================\r\n\r\n");

    hw_i2c_init();

    if (i2c_flag_get(HW_I2C_PERIPH, I2C_FLAG_I2CBSY)) {
        printf("[WARN] Bus stuck, resetting...\r\n");
        hw_i2c_bus_reset();
    }

    delay_1ms(10);

    printf("Scanning I2C bus...\r\n");
    hw_i2c_scan(found_list, &found_count);

    printf("Found %u device(s):", found_count);
    for (uint8_t i = 0; i < found_count; i++) printf(" 0x%02X", found_list[i]);
    printf("\r\n\r\n");

    for (uint8_t i = 0; i < found_count; i++) {
        printf("  chip_id @ 0x%02X -> ", found_list[i]);
        uint8_t chip_id;
        if (hw_i2c_bus_read(found_list[i], 0xD0, &chip_id, 1) == 0) {
            printf("0x%02X", chip_id);
            if (chip_id == 0x58) { printf("  <-- BMP280"); bmp280_addr = found_list[i]; }
        } else {
            printf("FAIL");
        }
        printf("\r\n");
    }
    printf("\r\n");

    if (bmp280_addr == 0) {
        printf("No BMP280 found. Halting.\r\n");
        while (1) delay_1ms(500);
    }

    bmp280.dev_addr = bmp280_addr;
    bmp280.bus_write = hw_i2c_bus_write;
    bmp280.bus_read = hw_i2c_bus_read;
    bmp280.delay_msec = delay_ms;

    if (bmp280_init(&bmp280) != 0) {
        printf("[FAIL] BMP280 init error\r\n");
        while (1);
    }
    printf("BMP280 OK  chip_id=0x%02X\r\n\r\n", bmp280.chip_id);

    bmp280_set_work_mode(BMP280_STANDARD_RESOLUTION_MODE);
    bmp280_set_power_mode(BMP280_NORMAL_MODE);

    /* Take first sample as reference */
    {
        s32 t;
        u32 p;
        if (bmp280_read_pressure_temperature(&p, &t) == 0) {
            ref_pressure_hpa = (float)p / 100.0f;
            float temp_c = (float)t / 100.0f;
            ref_altitude_m = altitude_abs(ref_pressure_hpa);
            kalman_1d_init(&kalman_alt, ref_altitude_m, KALMAN_Q, KALMAN_R);
            printf("Reference: P=%.1fhPa T=%.1fC Alt=%.1fm\r\n\r\n",
                   ref_pressure_hpa, temp_c, ref_altitude_m);
        }
    }

    delay_1ms(100);
    printf("    time   | Pressure |  Abs Alt |  Rel Alt | Kalman Rel\r\n");
    printf("-----------|----------|----------|----------|-----------\r\n");

    uint32_t last_print = 0;

    while (1) {
        s32 temp_raw;
        u32 pres_raw;

        if (bmp280_read_pressure_temperature(&pres_raw, &temp_raw) == 0) {
            float pres_hpa = (float)pres_raw / 100.0f;
            float temp_c   = (float)temp_raw / 100.0f;

            float abs_alt  = altitude_abs(pres_hpa);
            float rel_alt  = altitude_rel_accurate(pres_hpa, ref_pressure_hpa, temp_c);
            float kal_abs  = kalman_1d_update(&kalman_alt, abs_alt);
            float kal_rel  = kal_abs - ref_altitude_m;

            uint32_t now = systick_get_ms();
            if (now - last_print >= 100) {
                printf("%4u.%03u | %8.1f | %8.1f | %8.1f | %9.1f\r\n",
                       now / 1000, now % 1000, pres_hpa, abs_alt, rel_alt, kal_rel);
                last_print = now;
            }
        }
        delay_1ms(50);
    }
}