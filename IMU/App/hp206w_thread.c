#include "ch.h"
#include "hp206_hw_i2c.h"
#include "board/board.h"
#include "altitude.h"
#include <stdio.h>

#define HP206W_ADDR 0x76
#define HP20X_SOFT_RST 0x06
#define HP20X_ANA_CAL 0x28
#define HP20X_READ_PT 0x10
#define HP20X_READ_A 0x31
#define HP20X_WR_CONVERT_CMD 0x40
#define HP20X_CONVERT_OSR4096 0 << 2
#define HP20X_CONVERT_OSR2048 1 << 2
#define HP20X_CONVERT_OSR1024 2 << 2
#define HP20X_CONVERT_OSR512 3 << 2
#define HP20X_CONVERT_OSR256 4 << 2
#define HP20X_CONVERT_OSR128 5 << 2

#define HP206W_LOOP_MS 200
#define HP206W_CONV_DELAY_MS 74

#define HP206_KF_Q 0.0001f
#define HP206_KF_R 0.0004f

THD_WORKING_AREA(wa_hp206w, 1024);

void hp206w_thread(void *arg)
{
    (void)arg;
    chRegSetThreadName("hp206w");
    uint8_t buf[6];

    hp206_i2c_init();

    if (!hp206_i2c_write_cmd(HP206W_ADDR, HP20X_SOFT_RST))
    {
        printf("[hp206w] soft reset FAIL\r\n");
        while (true)
            chThdSleepMilliseconds(500);
    }
    chThdSleepMilliseconds(30);

    printf("[hp206w] ready\r\n");
    printf("  RawP(hPa) | FilP(hPa) |  T(C)  | RawAlt(m) | FilAlt(m) | CalcAlt(m) | FilCalcAlt(m) | Rel12(m) | FilRel12(m)\r\n");
    printf("------------|-----------|--------|-----------|-----------|------------|---------------|----------|-------------\r\n");

    kalman_1d_t kf_p, kf_a;
    int kf_init = 0;
    static float ref_p_hpa = 0.0f;

    systime_t wake = chVTGetSystemTimeX();

    while (true)
    {
        wake = chVTGetSystemTimeX();

        if (!hp206_i2c_write_cmd(HP206W_ADDR, HP20X_WR_CONVERT_CMD | HP20X_CONVERT_OSR4096))
        {
            printf("[hp206w] convert cmd FAIL\r\n");
            chThdSleepUntilWindowed(wake, wake + TIME_MS2I(HP206W_LOOP_MS));
            continue;
        }

        chThdSleepMilliseconds(HP206W_CONV_DELAY_MS);

        if (!hp206_i2c_write_cmd(HP206W_ADDR, HP20X_READ_PT))
        {
            printf("[hp206w] read_pt cmd FAIL\r\n");
            chThdSleepUntilWindowed(wake, wake + TIME_MS2I(HP206W_LOOP_MS));
            continue;
        }

        if (!hp206_i2c_read(HP206W_ADDR, buf, 6))
        {
            printf("[hp206w] read PT data FAIL\r\n");
            chThdSleepUntilWindowed(wake, wake + TIME_MS2I(HP206W_LOOP_MS));
            continue;
        }

        long t_raw = ((long)buf[0] << 16) | ((long)buf[1] << 8) | buf[2];
        if (t_raw > 0x7FFFFF)
            t_raw -= 16777216L;
        double temp = (double)t_raw / 100.0;

        long p_raw = ((long)buf[3] << 16) | ((long)buf[4] << 8) | buf[5];
        double pres = (double)p_raw / 100.0;

        if (!hp206_i2c_write_cmd(HP206W_ADDR, HP20X_READ_A))
        {
            printf("[hp206w] read_alt cmd FAIL\r\n");
            chThdSleepUntilWindowed(wake, wake + TIME_MS2I(HP206W_LOOP_MS));
            continue;
        }

        if (!hp206_i2c_read(HP206W_ADDR, buf, 3))
        {
            printf("[hp206w] read ALT data FAIL\r\n");
            chThdSleepUntilWindowed(wake, wake + TIME_MS2I(HP206W_LOOP_MS));
            continue;
        }

        long a_raw = ((long)buf[0] << 16) | ((long)buf[1] << 8) | buf[2];
        if (a_raw > 0x7FFFFF)
            a_raw -= 16777216L;
        double alt = (double)a_raw / 100.0;

        if (!kf_init)
        {
            kalman_1d_init(&kf_p, (float)pres, HP206_KF_Q, HP206_KF_R);
            kalman_1d_init(&kf_a, (float)alt, HP206_KF_Q, HP206_KF_R);
            ref_p_hpa = (float)pres;
            kf_init = 1;
        }

        float fil_p = kalman_1d_update(&kf_p, (float)pres);
        float fil_a = kalman_1d_update(&kf_a, (float)alt);

        float calc_alt = altitude_abs((float)pres);
        float fil_calc_alt = altitude_abs(fil_p);

        printf(" %10.2f,%9.2f,%6.2f,%9.2f,%9.2f,%9.2f,%9.2f\r\n",
               pres, fil_p, temp, alt, fil_a, calc_alt, fil_calc_alt);

        chThdSleepUntilWindowed(wake, wake + TIME_MS2I(HP206W_LOOP_MS));
    }
}
