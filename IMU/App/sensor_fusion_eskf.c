#include "ch.h"
#include "gd32f30x.h"
#include "bmi323.h"
#include "bmi323_hal.h"
#include "bmp280_hal.h"
#include "spi0.h"

#include "attitude_eskf.h"
#include "board/board.h"
#include "sensor_fusion_eskf.h"
#include <stdio.h>
#include <math.h>

fusion_output_t g_fusion_out = {0};
MUTEX_DECL(g_fusion_mtx);

static struct bmi3_dev g_bmi_dev;
static bmp280_hal_t g_bmp_ctx;
static attitude_eskf_t g_eskf;

static float g_P_ref;
static float g_Base_Altitude;
static uint8_t g_last_measuring;
static volatile bool cal_request = true;

void fusion_eskf_request_calibrate(void)
{
    cal_request = true;
}

float pressure_to_altitude(float pres_hpa, float p_ref_hpa)
{
    return BARO_SCALE * (1.0f - powf(pres_hpa / p_ref_hpa, BARO_EXPONENT));
}

static void eskf_calibrate(void)
{
    bmi3_raw_data_t raw;
    float gyr_sum[3] = {0};
    float acc_mag_sum = 0.0f;
    float alt_sum = 0.0f;
    int imu_valid = 0;
    int baro_valid = 0;
    uint8_t cal_last_measuring = 1;

    printf("[eskf] calibrating (keep sensor still for 1s)...\r\n");

    for (int i = 0; i < ESKF_CALIB_SAMPLES + ESKF_CALIB_DISCARD; i++)
    {
        if (i < ESKF_CALIB_DISCARD)
        {
            chThdSleepMilliseconds(3);
            continue;
        }

        if (bmi3_read_all(&g_bmi_dev, &raw) == BMI3_OK)
        {
            gyr_sum[0] += raw.gyr_x;
            gyr_sum[1] += raw.gyr_y;
            gyr_sum[2] += raw.gyr_z;

            float ax = bmi323_lsb_to_g(raw.acc_x, ESKF_ACC_RANGE, BMI323_SENSOR_BIT_WIDTH);
            float ay = bmi323_lsb_to_g(raw.acc_y, ESKF_ACC_RANGE, BMI323_SENSOR_BIT_WIDTH);
            float az = bmi323_lsb_to_g(raw.acc_z, ESKF_ACC_RANGE, BMI323_SENSOR_BIT_WIDTH);
            acc_mag_sum += sqrtf(ax * ax + ay * ay + az * az);
            imu_valid++;
        }

        uint8_t cal_status;
        if (bmp280_hal_read_status(&g_bmp_ctx, &cal_status) == 0)
        {
            uint8_t cal_measuring = (cal_status & BMP280_STATUS_REG_MEASURING__MSK) ? 1 : 0;
            if (cal_measuring == 0 && cal_last_measuring == 1)
            {
                float pres, temp;
                if (bmp280_hal_read(&g_bmp_ctx, &pres, &temp) == 0)
                {
                    alt_sum += pressure_to_altitude(pres, SEA_LEVEL_PRESSURE_HPA);
                    baro_valid++;
                }
            }
            cal_last_measuring = cal_measuring;
        }

        chThdSleepMilliseconds(3);
    }

    if (imu_valid > 0)
    {
        float scale = bmi323_lsb_to_radps(1, ESKF_GYR_RANGE, BMI323_SENSOR_BIT_WIDTH);
        float bx = (gyr_sum[0] / imu_valid) * scale;
        float by = (gyr_sum[1] / imu_valid) * scale;
        float bz = (gyr_sum[2] / imu_valid) * scale;
        eskf_set_gyro_bias(&g_eskf, bx, by, bz);

        float g_local = acc_mag_sum / imu_valid;
        g_eskf.g_ref = g_local * G_STANDARD;
        g_fusion_out.g_ref = g_local;

        printf("[eskf] gyro_bias: %.4f %.4f %.4f rad/s\r\n", bx, by, bz);
        printf("[eskf] G_ref: %.4f g  (%.4f m/s²)\r\n", g_local, g_eskf.g_ref);
    }

    if (baro_valid > 0)
    {
        g_Base_Altitude = alt_sum / baro_valid;
        g_P_ref = SEA_LEVEL_PRESSURE_HPA * powf(1.0f - g_Base_Altitude / BARO_SCALE, 1.0f / BARO_EXPONENT);
        printf("[eskf] Base_Altitude: %.2f m, P_ref: %.2f hPa\r\n",
               g_Base_Altitude, g_P_ref);
    }

    g_eskf.z = 0.0f;
    g_eskf.vz = 0.0f;
    g_eskf.a_bias = 0.0f;

    printf("[eskf] calibration done (%d imu, %d baro samples)\r\n\r\n", imu_valid, baro_valid);
}
#include "timer5.h"
#include "app_led.h"
void sensor_fusion_eskf_thread(void *arg)
{
    (void)arg;
    chRegSetThreadName("eskf");

    int8_t rslt = bmi3_interface_init(&g_bmi_dev, BMI3_SPI_INTF);
    if (rslt != BMI323_OK)
    {
        printf("[eskf] BMI323 interface init FAIL\r\n");
        while (true)
            chThdSleepMilliseconds(500);
    }

    rslt = bmi323_init(&g_bmi_dev);
    if (rslt != BMI323_OK)
    {
        printf("[eskf] BMI323 chip init FAIL (chip_id=0x%02X)\r\n", g_bmi_dev.chip_id);
        while (true)
            chThdSleepMilliseconds(500);
    }
    printf("[eskf] BMI323 chip_id=0x%02X\r\n", g_bmi_dev.chip_id);

    rslt = bmi323_set_accel_gyro_config_ranged(&g_bmi_dev,
                                               BMI3_ACC_ODR_200HZ, BMI3_GYR_ODR_200HZ,
                                               BMI3_ACC_RANGE_4G, BMI3_GYR_RANGE_500DPS);
    if (rslt != BMI323_OK)
    {
        printf("[eskf] BMI323 config FAIL\r\n");
        while (true)
            chThdSleepMilliseconds(500);
    }

    if (bmp280_hal_init_fusion(&g_bmp_ctx) != 0)
    {
        printf("[eskf] BMP280 init FAIL\r\n");
        while (true)
            chThdSleepMilliseconds(500);
    }

    g_eskf.gyro_noise = GYR_NOISE_STD;
    g_eskf.acc_noise = ACC_NOISE_STD;
    g_eskf.baro_noise = BARO_NOISE_STD;
    g_eskf.bias_rw = BIAS_RW_STD;
    eskf_init(&g_eskf);

    eskf_calibrate();
    cal_request = false;

    bmi3_raw_data_t raw;
    uint32_t static_cnt = 0;
    g_last_measuring = 1;
    systime_t wake_time = chVTGetSystemTimeX();
    while (true)
    {
        wake_time = chVTGetSystemTimeX();
        led_toggle();
        chMtxLock(&g_fusion_mtx);

        if (cal_request)
        {
            chMtxUnlock(&g_fusion_mtx);
            eskf_calibrate();
            wake_time = chVTGetSystemTimeX();  // 校准完成后，更新时间戳
            cal_request = false;
            chMtxLock(&g_fusion_mtx);
        }

        rslt = bmi3_read_all(&g_bmi_dev, &raw);
        if (rslt != BMI3_OK)
        {
            chMtxUnlock(&g_fusion_mtx);
            chThdSleepUntilWindowed(wake_time, wake_time + TIME_MS2I(5));
            continue;
        }

        float acc_x = bmi323_lsb_to_g(raw.acc_x, ESKF_ACC_RANGE, BMI323_SENSOR_BIT_WIDTH);
        float acc_y = bmi323_lsb_to_g(raw.acc_y, ESKF_ACC_RANGE, BMI323_SENSOR_BIT_WIDTH);
        float acc_z = bmi323_lsb_to_g(raw.acc_z, ESKF_ACC_RANGE, BMI323_SENSOR_BIT_WIDTH);
        float gyr_x = bmi323_lsb_to_radps(raw.gyr_x, ESKF_GYR_RANGE, BMI323_SENSOR_BIT_WIDTH);
        float gyr_y = bmi323_lsb_to_radps(raw.gyr_y, ESKF_GYR_RANGE, BMI323_SENSOR_BIT_WIDTH);
        float gyr_z = bmi323_lsb_to_radps(raw.gyr_z, ESKF_GYR_RANGE, BMI323_SENSOR_BIT_WIDTH);

        float acc_body_x = acc_x * G_STANDARD;
        float acc_body_y = acc_y * G_STANDARD;
        float acc_body_z = acc_z * G_STANDARD;

        g_fusion_out.acc_x = acc_x;
        g_fusion_out.acc_y = acc_y;
        g_fusion_out.acc_z = acc_z;
        g_fusion_out.gyr_x = gyr_x;
        g_fusion_out.gyr_y = gyr_y;
        g_fusion_out.gyr_z = gyr_z;

        eskf_predict(&g_eskf, gyr_x, gyr_y, gyr_z,
                     acc_body_x, acc_body_y, acc_body_z, ESKF_DT);

        float acc_mag = sqrtf(acc_x * acc_x + acc_y * acc_y + acc_z * acc_z);
        if (fabsf(acc_mag - g_fusion_out.g_ref) < ACC_MAG_THRESHOLD)
        {
            float var = ACC_NOISE_STD * ACC_NOISE_STD;
            eskf_update_accel(&g_eskf, acc_body_x, acc_body_y, acc_body_z, var);
        }

        float roll, pitch, yaw;
        eskf_get_euler(&g_eskf, &roll, &pitch, &yaw);
        g_fusion_out.roll_deg = roll * RAD_TO_DEG;
        g_fusion_out.pitch_deg = pitch * RAD_TO_DEG;
        g_fusion_out.yaw_deg = yaw * RAD_TO_DEG;
        g_fusion_out.tilt_deg = eskf_get_tilt(&g_eskf);
        g_fusion_out.q[0] = g_eskf.q[0];
        g_fusion_out.q[1] = g_eskf.q[1];
        g_fusion_out.q[2] = g_eskf.q[2];
        g_fusion_out.q[3] = g_eskf.q[3];

        g_fusion_out.altitude = g_eskf.z + g_Base_Altitude;
        g_fusion_out.altitude_rel = g_eskf.z;
        g_fusion_out.vz = g_eskf.vz;
        g_fusion_out.a_bias = g_eskf.a_bias;
        g_fusion_out.az_earth = eskf_get_az_earth(&g_eskf,
                                                  acc_body_x, acc_body_y, acc_body_z);

        float gyr_mag = sqrtf(gyr_x * gyr_x + gyr_y * gyr_y + gyr_z * gyr_z);
        if (fabsf(g_fusion_out.az_earth) < STATIC_AZ_THRESH && gyr_mag < STATIC_GYR_THRESH)
        {
            if (static_cnt < STATIC_COUNT_THRESH)
                static_cnt++;
            if (static_cnt >= STATIC_COUNT_THRESH)
                g_fusion_out.is_static = true;
        }
        else
        {
            static_cnt = 0;
            g_fusion_out.is_static = false;
        }

        if (g_fusion_out.is_static)
        {
            eskf_update_zupt(&g_eskf, 0.0001f);
        }

        g_fusion_out.baro_updated = false;
        uint8_t status;
        if (bmp280_hal_read_status(&g_bmp_ctx, &status) == 0)
        {
            uint8_t measuring = (status & BMP280_STATUS_REG_MEASURING__MSK) ? 1 : 0;
            if (measuring == 0 && g_last_measuring == 1)
            {
                float pres, temp;
                if (bmp280_hal_read(&g_bmp_ctx, &pres, &temp) == 0 && g_P_ref > 1.0f && pres > 1.0f)
                {
                    float z_baro = pressure_to_altitude(pres, g_P_ref);
                    g_fusion_out.pressure_hpa = pres;
                    g_fusion_out.temperature_c = temp;
                    g_fusion_out.baro_updated = true;

                    float R_baro = g_eskf.baro_noise * g_eskf.baro_noise;
                    eskf_update_baro(&g_eskf, z_baro, R_baro);

                    g_fusion_out.altitude = g_eskf.z + g_Base_Altitude;
                    g_fusion_out.altitude_rel = g_eskf.z;
                }
            }
            g_last_measuring = measuring;
        }
        g_fusion_out.loop_us = 0;
        chMtxUnlock(&g_fusion_mtx);
        led_toggle();
        chThdSleepUntilWindowed(wake_time, wake_time + TIME_MS2I(5));
    }
}
