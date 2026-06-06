/*
 * 传感器融合线程 — BMI323 (IMU) + BMP280 (气压计)
 *
 * 高度漂移控制策略:
 *   1. 短时抗漂移: is_static 状态机在设备静止时将 Vz 钳位至 0,
 *      气压计增益自然生效, 实现桌面级"绝对不漂移"。
 *   2. 长时漂移: 承认大气压力缓慢变化属于物理现象。
 *      互补滤波器保持对气压观测的长期信任 (K1/K2/K3 不变),
 *      以避免 IMU 积分发散。
 *
 * BMP280 补偿链路:
 *   bmp280_hal_read() → bmp280_read_pressure_temperature()
 *   → bmp280_get_calib_param() 已读取 dig_T1~T3 / dig_P1~P9
 *   → bmp280_compensate_T_int32() / bmp280_compensate_P_int32()
 *   应用层获得的数据已是 hPa 单位的全温度补偿气压,
 *   无需自行编写补偿公式。
 */

#include "ch.h"
#include "gd32f30x.h"
#include "bmi323.h"
#include "bmi323_hal.h"
#include "bmp280_hal.h"
#include "spi0.h"
#include "attitude_ekf.h"
#include "altitude.h"
#include "board/board.h"
#include "sensor_fusion.h"
#include <stdio.h>
#include <math.h>

static fusion_output_t g_fusion = {0};

static struct bmi3_dev g_bmi_dev;
static bmp280_hal_t    g_bmp_ctx;
static attitude_ekf_t  g_ekf;

static float   g_P_ref;
static float   g_Base_Altitude;
static uint8_t g_last_measuring;

static void fusion_calibrate(void)
{
    bmi3_raw_data_t raw;
    float gyr_sum[3] = {0};
    float acc_mag_sum = 0.0f;
    float alt_sum = 0.0f;
    int valid = 0;
    int alt_valid = 0;
    uint8_t cal_last_measuring = 1;

    printf("[fusion] calibrating (keep sensor still for 1s)...\r\n");

    for (int i = 0; i < FUSION_CALIB_SAMPLES + FUSION_CALIB_DISCARD; i++)
    {
        if (i < FUSION_CALIB_DISCARD)
        {
            chThdSleepMilliseconds(FUSION_LOOP_MS);
            continue;
        }

        if (bmi3_read_all(&g_bmi_dev, &raw) == BMI3_OK)
        {
            gyr_sum[0] += raw.gyr_x;
            gyr_sum[1] += raw.gyr_y;
            gyr_sum[2] += raw.gyr_z;

            float ax = bmi323_lsb_to_g(raw.acc_x, FUSION_ACC_RANGE, BMI323_SENSOR_BIT_WIDTH);
            float ay = bmi323_lsb_to_g(raw.acc_y, FUSION_ACC_RANGE, BMI323_SENSOR_BIT_WIDTH);
            float az = bmi323_lsb_to_g(raw.acc_z, FUSION_ACC_RANGE, BMI323_SENSOR_BIT_WIDTH);
            acc_mag_sum += sqrtf(ax * ax + ay * ay + az * az);
            valid++;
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
                    alt_sum += BARO_SCALE * (1.0f - powf(pres / SEA_LEVEL_PRESSURE_HPA, BARO_EXPONENT));
                    alt_valid++;
                }
            }
            cal_last_measuring = cal_measuring;
        }

        chThdSleepMilliseconds(FUSION_LOOP_MS);
    }

    if (valid > 0)
    {
        float scale = bmi323_lsb_to_radps(1, FUSION_GYR_RANGE, BMI323_SENSOR_BIT_WIDTH);
        float bx = (gyr_sum[0] / valid) * scale;
        float by = (gyr_sum[1] / valid) * scale;
        float bz = (gyr_sum[2] / valid) * scale;
        attitude_ekf_set_gyro_bias(&g_ekf, bx, by, bz);
        g_fusion.g_ref = acc_mag_sum / valid;
        printf("[fusion] gyro_bias: %.4f %.4f %.4f rad/s\r\n", bx, by, bz);
        printf("[fusion] G_ref: %.4f g\r\n", g_fusion.g_ref);
    }

    if (alt_valid > 0)
    {
        g_Base_Altitude = alt_sum / alt_valid;
        g_P_ref = SEA_LEVEL_PRESSURE_HPA
                * powf(1.0f - g_Base_Altitude / BARO_SCALE, 1.0f / BARO_EXPONENT);
        printf("[fusion] Base_Altitude: %.2f m, P_ref: %.2f hPa\r\n", g_Base_Altitude, g_P_ref);
    }

    printf("[fusion] calibration done (%d imu, %d baro samples)\r\n", valid, alt_valid);
}

void sensor_fusion_thread(void *arg)
{
    (void)arg;
    chRegSetThreadName("fusion");

    int8_t rslt = bmi3_interface_init(&g_bmi_dev, BMI3_SPI_INTF);
    if (rslt != BMI323_OK)
    {
        printf("[fusion] BMI323 interface init FAIL\r\n");
        while (true) chThdSleepMilliseconds(500);
    }

    rslt = bmi323_init(&g_bmi_dev);
    if (rslt != BMI323_OK)
    {
        printf("[fusion] BMI323 chip init FAIL (chip_id=0x%02X)\r\n", g_bmi_dev.chip_id);
        while (true) chThdSleepMilliseconds(500);
    }
    printf("[fusion] BMI323 found chip_id=0x%02X\r\n", g_bmi_dev.chip_id);

    rslt = bmi323_set_accel_gyro_config_ranged(&g_bmi_dev,
        BMI3_ACC_ODR_200HZ, BMI3_GYR_ODR_200HZ,
        BMI3_ACC_RANGE_4G, BMI3_GYR_RANGE_500DPS);
    if (rslt != BMI323_OK)
    {
        printf("[fusion] BMI323 config FAIL\r\n");
        while (true) chThdSleepMilliseconds(500);
    }

    if (bmp280_hal_init_fusion(&g_bmp_ctx) != 0)
    {
        printf("[fusion] BMP280 init FAIL\r\n");
        while (true) chThdSleepMilliseconds(500);
    }

    g_ekf.gyro_noise_std = GYR_NOISE_STD;
    g_ekf.acc_noise_std = ACC_NOISE_BASE;
    attitude_ekf_init(&g_ekf);

    fusion_calibrate();

    bmi3_raw_data_t raw;
    uint32_t static_cnt = 0;
    g_last_measuring = 1;

    printf("\r\n[fusion] 200Hz loop started\r\n");

    systime_t wake_time = chVTGetSystemTimeX();

    while (true)
    {
        rslt = bmi3_read_all(&g_bmi_dev, &raw);
        if (rslt != BMI3_OK)
        {
            systime_t next_time = chTimeAddX(wake_time, TIME_MS2I(FUSION_LOOP_MS));
            chThdSleepUntilWindowed(wake_time, next_time);
            wake_time = next_time;
            continue;
        }

        float acc_x = bmi323_lsb_to_g(raw.acc_x, FUSION_ACC_RANGE, BMI323_SENSOR_BIT_WIDTH);
        float acc_y = bmi323_lsb_to_g(raw.acc_y, FUSION_ACC_RANGE, BMI323_SENSOR_BIT_WIDTH);
        float acc_z = bmi323_lsb_to_g(raw.acc_z, FUSION_ACC_RANGE, BMI323_SENSOR_BIT_WIDTH);
        float gyr_x = bmi323_lsb_to_radps(raw.gyr_x, FUSION_GYR_RANGE, BMI323_SENSOR_BIT_WIDTH);
        float gyr_y = bmi323_lsb_to_radps(raw.gyr_y, FUSION_GYR_RANGE, BMI323_SENSOR_BIT_WIDTH);
        float gyr_z = bmi323_lsb_to_radps(raw.gyr_z, FUSION_GYR_RANGE, BMI323_SENSOR_BIT_WIDTH);

        g_fusion.acc_x = acc_x;
        g_fusion.acc_y = acc_y;
        g_fusion.acc_z = acc_z;
        g_fusion.gyr_x = gyr_x;
        g_fusion.gyr_y = gyr_y;
        g_fusion.gyr_z = gyr_z;

        attitude_ekf_predict(&g_ekf, gyr_x, gyr_y, gyr_z, FUSION_DT);

        float acc_mag = sqrtf(acc_x * acc_x + acc_y * acc_y + acc_z * acc_z);
        float gyr_mag_sq = gyr_x * gyr_x + gyr_y * gyr_y + gyr_z * gyr_z;

        if (fabsf(acc_mag - g_fusion.g_ref) < ACC_MAG_THRESHOLD)
        {
            float noise = ACC_NOISE_BASE * (1.0f + ACC_NOISE_SCALE * gyr_mag_sq / GYR_MAG_SQ_THRESH);
            attitude_ekf_update_acc_adaptive(&g_ekf, acc_x, acc_y, acc_z, noise);
        }

        attitude_ekf_get_euler(&g_ekf, &g_fusion.roll_rad, &g_fusion.pitch_rad, &g_fusion.yaw_rad);

        float q0 = g_ekf.q[0], q1 = g_ekf.q[1], q2 = g_ekf.q[2], q3 = g_ekf.q[3];
        float cos_tilt = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;
        if (cos_tilt > 1.0f) cos_tilt = 1.0f;
        if (cos_tilt < -1.0f) cos_tilt = -1.0f;
        g_fusion.tilt_cos = cos_tilt;
        g_fusion.tilt_deg = acosf(cos_tilt) * RAD_TO_DEG;

        float az_earth = QUAT_ROT_COEFF * (q1 * q3 + q0 * q2) * acc_x
                       + QUAT_ROT_COEFF * (q2 * q3 - q0 * q1) * acc_y
                       + (q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3) * acc_z;
        g_fusion.az_linear = (az_earth - g_fusion.g_ref) * G_STANDARD;

        float gyr_mag = sqrtf(gyr_mag_sq);
        if (fabsf(g_fusion.az_linear) < STATIC_AZ_THRESH && gyr_mag < STATIC_GYRO_THRESH)
        {
            if (static_cnt < STATIC_COUNT_THRESH)
                static_cnt++;
            if (static_cnt >= STATIC_COUNT_THRESH)
                g_fusion.is_static = true;
        }
        else
        {
            static_cnt = 0;
            g_fusion.is_static = false;
        }

        g_fusion.v_z += (g_fusion.az_linear - g_fusion.a_bias) * FUSION_DT;
        g_fusion.z_est += g_fusion.v_z * FUSION_DT;

        if (g_fusion.is_static)
        {
            g_fusion.v_z *= STATIC_VZ_DECAY;
            if (fabsf(g_fusion.v_z) < STATIC_VZ_DEADBAND)
                g_fusion.v_z = 0.0f;
        }

        g_fusion.baro_updated = false;
        uint8_t status;
        if (bmp280_hal_read_status(&g_bmp_ctx, &status) == 0)
        {
            uint8_t measuring = (status & BMP280_STATUS_REG_MEASURING__MSK) ? 1 : 0;

            if (measuring == 0 && g_last_measuring == 1)
            {
                float pres, temp;
                if (bmp280_hal_read(&g_bmp_ctx, &pres, &temp) == 0)
                {
                    g_fusion.z_baro = BARO_SCALE * (1.0f - powf(pres / g_P_ref, BARO_EXPONENT))
                                    - g_Base_Altitude;
                    g_fusion.baro_updated = true;

                    float error = g_fusion.z_baro - g_fusion.z_est;
                    /*
                     * error > 0 → z_baro > z_est → 估计位置偏低
                     *   → 预测方程中 a_bias 偏大 (因为 a_bias 在 Vz 积分中被减去)
                     *   → 减小 a_bias 使未来 Vz 增大, Z_est 追赶上 z_baro
                     * error < 0 → z_baro < z_est → 估计位置偏高
                     *   → a_bias 偏小 (加速度被高估)
                     *   → 增大 a_bias 使未来 Vz 减小, Z_est 回落至 z_baro
                     */
                    g_fusion.z_est += COMPL_K1 * error;
                    g_fusion.v_z   += COMPL_K2 * error;
                    g_fusion.a_bias -= COMPL_K3 * error;
                }
            }
            g_last_measuring = measuring;
        }

        systime_t next_time = chTimeAddX(wake_time, TIME_MS2I(FUSION_LOOP_MS));
        chThdSleepUntilWindowed(wake_time, next_time);
        wake_time = next_time;
    }
}

const fusion_output_t *sensor_fusion_get_output(void)
{
    return &g_fusion;
}
