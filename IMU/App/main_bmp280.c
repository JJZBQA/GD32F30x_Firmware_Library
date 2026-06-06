/*!
    \file    main_bmp280.c
    \brief   BMP280 + SPI (CS=PA8, shared SPI0 with BMI323) + altitude + Kalman filter
*/

#include "gd32f30x.h"
#include "systick.h"
#include "core_debug.h"
#include "board/board.h"
#include "spi0.h"
#include "altitude.h"
#include <stdio.h>
#include "bmp280_hal.h"

#define KALMAN_Q  0.0001f
#define KALMAN_R  5.0f

static bmp280_hal_t bmp280;
static kalman_1d_t kalman_alt;

int main(void)
{
    systick_config();
    dwt_init();
    board_dbg_uart_init();

    printf("\r\n========================================\r\n");
    printf("  BMP280 Altitude + Kalman Filter (SPI)\r\n");
    printf("  SPI0: SCK=PA5 MISO=PA6 MOSI=PA7 CS=PA8\r\n");
    printf("========================================\r\n\r\n");

    spi0_init();

    if (bmp280_hal_init(&bmp280) != 0) {
        printf("[FAIL] BMP280 init error\r\n");
        while (1);
    }

    printf("BMP280 OK  chip_id=0x%02X\r\n\r\n", bmp280.dev.chip_id);

    bmp280_hal_set_ref(&bmp280);

    kalman_1d_init(&kalman_alt, bmp280.ref_altitude_m, KALMAN_Q, KALMAN_R);

    printf("Reference: P=%.1fhPa Alt=%.1fm\r\n\r\n",
           bmp280.ref_pressure_hpa, bmp280.ref_altitude_m);

    delay_1ms(100);
    printf("    time   | Pressure |  Abs Alt |  Rel Alt | Kalman Rel\r\n");
    printf("-----------|----------|----------|----------|-----------\r\n");

    uint32_t last_print = 0;

    while (1) {
        float pres_hpa, temp_c;
        if (bmp280_hal_read(&bmp280, &pres_hpa, &temp_c) == 0) {
            float abs_alt  = altitude_abs(pres_hpa);
            float rel_alt  = altitude_rel_accurate(pres_hpa, bmp280.ref_pressure_hpa, temp_c);
            float kal_abs  = kalman_1d_update(&kalman_alt, abs_alt);
            float kal_rel  = kal_abs - bmp280.ref_altitude_m;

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
