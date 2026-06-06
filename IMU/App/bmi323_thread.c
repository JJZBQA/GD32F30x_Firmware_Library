#include "ch.h"
#include "gd32f30x.h"
#include "bmi323.h"
#include "bmi323_hal.h"
#include "spi0.h"
#include "attitude_ekf.h"
#include "core_debug.h"
#include "board/board.h"
#include "main_threads.h"
#include <stdio.h>
#include <math.h>
#include "core_debug.h"

/*
 * BMI323 姿态估计线程 @ 200Hz
 *
 * 流程:
 *   1. 陀螺仪静态标定 (取 200 样本平均)
 *   2. 以 chThdSleepUntilWindowed 做精确 5ms 周期循环
 *   3. 每次循环: 1 次 SPI 突发读取 14 字节 → EKF predict + update → 欧拉角
 *
 * EKF 自适应:
 *   - 静止/慢转: 加速度计噪声 = 0.15g, 陀螺噪声 = 0.05 rad/s
 *   - 快转时 (gyr > 3 rad/s ≈ 172°/s): 噪声按 gyro² 比例放大
 *   - 重力模长检查: |acc_mag - 1g| > 0.15g 时跳过加速度计更新
 */

#define BMI323_LOOP_MS 5    // 控制周期 5ms (=200Hz)
#define BMI323_DT 0.005f    // EKF 时间步长 (s)，必须与 LOOP_MS 一致
#define PRINT_DIVIDER 10    // 每 10 帧打印一次姿态输出
#define HEADER_INTERVAL 200 // 每 200 行重打一次列标题
#define CALIB_SAMPLES 200   // 陀螺零偏标定采样数 (200×5ms=1s)

#define ACC_NOISE_BASE 0.15f    // 加速度计测量噪声标准差 (g)
                                // ↓调小(0.05): EKF 更信任 ACC，收敛快，但受运动加速度干扰大
                                // ↑调大(0.50): EKF 更信任陀螺积分，抗运动干扰强，但收敛慢
#define GYR_NOISE_STD 0.05f     // 陀螺过程噪声标准差 (rad/s)
                                // ↓调小(0.01): 协方差增长慢，静止时更稳定，但快速转动后回正慢
                                // ↑调大(0.10): 协方差增长快，转动后姿态快速收敛，但静噪增大
#define ACC_MAG_THRESHOLD 0.15f // |acc_mag - 1g| 超过此值跳过 ACC 更新
                                // ↓调小(0.08): 更严格检测运动加速度，防误修正，但正常运动时也易跳过
                                // ↑调大(0.30): 允许更大运动加速度时仍做修正，但振动时可能引入错误
#define GYR_MAG_SQ_THRESH 9.0f  // 陀螺速率平方门限 (rad/s)² ≈ 3 rad/s ≈ 172°/s
                                // ↓调小(4.0): 更低转速就开始放大 ACC 噪声，高速修正量更小
                                // ↑调大(16.0): 更高转速才放大 ACC 噪声，低速段修正更强

THD_WORKING_AREA(wa_bmi323, 3072);

static void gyro_bias_calibrate(struct bmi3_dev *dev, attitude_ekf_t *ekf)
{
    bmi3_raw_data_t raw;
    float sum[3] = {0};
    int valid = 0;

    printf("[bmi323] calibrating gyro bias (keep sensor still)...\r\n");

    for (int i = 0; i < CALIB_SAMPLES + 40; i++)
    {
        if (i < 40)
        {
            chThdSleepMilliseconds(5);
            continue;
        }

        int8_t rslt = bmi3_read_all(dev, &raw);

        if (rslt == BMI3_OK)
        {
            sum[0] += raw.gyr_x;
            sum[1] += raw.gyr_y;
            sum[2] += raw.gyr_z;
            valid++;
        }
        chThdSleepMilliseconds(5);
    }

    if (valid > 0)
    {
        float scale = bmi323_lsb_to_radps(1, BMI323_DEFAULT_GYR_RANGE, BMI323_SENSOR_BIT_WIDTH);
        float bx = (sum[0] / valid) * scale;
        float by = (sum[1] / valid) * scale;
        float bz = (sum[2] / valid) * scale;
        attitude_ekf_set_gyro_bias(ekf, bx, by, bz);
        printf("[bmi323] gyro bias: %.4f %.4f %.4f rad/s\r\n", bx, by, bz);
    }
    printf("[bmi323] calibration done (%d samples)\r\n", valid);
}

void bmi323_thread(void *arg)
{
    (void)arg;
    chRegSetThreadName("bmi323");

    struct bmi3_dev dev = {0};
    int8_t rslt;

    rslt = bmi3_interface_init(&dev, BMI3_SPI_INTF);
    if (rslt != BMI323_OK)
    {
        printf("[bmi323] interface init FAIL\r\n");
        while (true)
            chThdSleepMilliseconds(500);
    }

    rslt = bmi323_init(&dev);
    if (rslt != BMI323_OK)
    {
        printf("[bmi323] chip init FAIL (chip_id=0x%02X)\r\n", dev.chip_id);
        while (true)
            chThdSleepMilliseconds(500);
    }
    printf("[bmi323] found! chip_id=0x%02X\r\n", dev.chip_id);

    rslt = bmi323_set_accel_gyro_config(&dev, BMI3_ACC_ODR_200HZ, BMI3_GYR_ODR_200HZ);
    if (rslt != BMI323_OK)
    {
        printf("[bmi323] config FAIL\r\n");
        while (true)
            chThdSleepMilliseconds(500);
    }

    attitude_ekf_t ekf;
    ekf.gyro_noise_std = GYR_NOISE_STD;
    ekf.acc_noise_std = ACC_NOISE_BASE;
    attitude_ekf_init(&ekf);

    gyro_bias_calibrate(&dev, &ekf);

    bmi3_raw_data_t raw;
    uint32_t iter = 0;

    printf("\r\n[bmi323] EKF @ 200Hz\r\n");
    printf("  Roll(°)   Pitch(°)    Yaw(°)   Tilt(°)  |  AccX(g)  AccY(g)  AccZ(g)  |  GyrX(d/s) GyrY(d/s) GyrZ(d/s)\r\n");
    printf("-------------------------------------------------------------------------------------------------------\r\n");

    systime_t wake_time = chVTGetSystemTimeX();

    while (true)
    {
        wake_time = chVTGetSystemTimeX(); // 获取开始运行时的时间

        rslt = bmi3_read_all(&dev, &raw);

        if (rslt != BMI3_OK)
        {
            chThdSleepUntilWindowed(wake_time, wake_time + TIME_MS2I(BMI323_LOOP_MS));
            continue;
        }

        float acc_x = bmi323_lsb_to_g(raw.acc_x, BMI323_DEFAULT_ACC_RANGE, dev.resolution);
        float acc_y = bmi323_lsb_to_g(raw.acc_y, BMI323_DEFAULT_ACC_RANGE, dev.resolution);
        float acc_z = bmi323_lsb_to_g(raw.acc_z, BMI323_DEFAULT_ACC_RANGE, dev.resolution);
        float gyr_x = bmi323_lsb_to_radps(raw.gyr_x, BMI323_DEFAULT_GYR_RANGE, BMI323_SENSOR_BIT_WIDTH);
        float gyr_y = bmi323_lsb_to_radps(raw.gyr_y, BMI323_DEFAULT_GYR_RANGE, BMI323_SENSOR_BIT_WIDTH);
        float gyr_z = bmi323_lsb_to_radps(raw.gyr_z, BMI323_DEFAULT_GYR_RANGE, BMI323_SENSOR_BIT_WIDTH);

        attitude_ekf_predict(&ekf, gyr_x, gyr_y, gyr_z, BMI323_DT);

        float acc_mag = sqrtf(acc_x * acc_x + acc_y * acc_y + acc_z * acc_z);
        float gyr_mag_sq = gyr_x * gyr_x + gyr_y * gyr_y + gyr_z * gyr_z;

        if (fabsf(acc_mag - 1.0f) < ACC_MAG_THRESHOLD)
        {
            float noise = ACC_NOISE_BASE * (1.0f + 3.0f * gyr_mag_sq / GYR_MAG_SQ_THRESH);
            attitude_ekf_update_acc_adaptive(&ekf, acc_x, acc_y, acc_z, noise);
        }

        float roll, pitch, yaw;
        attitude_ekf_get_euler(&ekf, &roll, &pitch, &yaw);
        float cos_tilt = ekf.q[0]*ekf.q[0] - ekf.q[1]*ekf.q[1]
                       - ekf.q[2]*ekf.q[2] + ekf.q[3]*ekf.q[3];
        if (cos_tilt > 1.0f) cos_tilt = 1.0f;
        if (cos_tilt < -1.0f) cos_tilt = -1.0f;
        float tilt_deg = acosf(cos_tilt) * 57.29578f;

        // if (iter % PRINT_DIVIDER == 0)
        // {
        //     printf(" %+7.2f,%+7.2f,%+8.2f,%+8.2f\r\n",
        //            roll * 57.29578f, pitch * 57.29578f, yaw * 57.29578f, tilt_deg);
        // }
        iter++;
        chThdSleepUntilWindowed(wake_time, wake_time + TIME_MS2I(BMI323_LOOP_MS));
    }
}
