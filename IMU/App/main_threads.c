#include "ch.h"
#include "main_threads.h"
#include "app_led.h"
#include "bmp280_hal.h"
#include "altitude.h"
#include <stdio.h>

THD_WORKING_AREA(wa_blink, 256);
THD_WORKING_AREA(wa_bmp280, 1024);

void blink_print_thread(void *arg)
{
    (void)arg;
    chRegSetThreadName("blink");
    while (true)
    {
        led_toggle();
        chThdSleepMilliseconds(500);
    }
}

void bmp280_thread(void *arg)
{
    (void)arg;
    chRegSetThreadName("bmp280");

    bmp280_hal_t bmp;

    if (bmp280_hal_init(&bmp, BMP280_I2C_ADDRESS1) != 0)
    {
        printf("[bmp280] init FAIL\r\n");
        while (true)
            chThdSleepMilliseconds(500);
    }

    chThdSleepMilliseconds(50);
    bmp280_hal_set_ref(&bmp);

    kalman_1d_t kal;
    kalman_1d_init(&kal, 0.0f, 0.0001f, 5.0f);

    float pres, temp;

    printf("[bmp280] P_ref=%.2fhPa\r\n\r\n", bmp.ref_pressure_hpa);
    printf("    P(hPa)   | T(C)  | AbsAlt(m) | RelAlt(m) | Kalman(m)\r\n");
    printf("-------------|-------|-----------|-----------|----------\r\n");

    while (true)
    {
        if (bmp280_hal_read(&bmp, &pres, &temp) == 0)
        {
            float abs_alt = altitude_abs(pres);
            float rel_alt = altitude_rel_accurate(pres, bmp.ref_pressure_hpa, temp);
            float kal_alt = kalman_1d_update(&kal, rel_alt);

            printf(" %10.2f,%5.1f,%9.2f,%9.2f,%8.2f\r\n",
                   pres, temp, abs_alt, rel_alt, kal_alt);
        }
        chThdSleepMilliseconds(200);
    }
}
