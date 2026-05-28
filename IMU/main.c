#include "gd32f30x.h"
#include "systick.h"
#include "gd32f303CB_eval.h"
#include "bmi323.h"
#include "bmi323_hal.h"
#include "core_debug.h"
#include <stdio.h>
#include <math.h>

#define SAMPLE_LIMIT 500

static float lsb_to_g(int16_t val, float g_range, uint8_t bit_width)
{
    float half_scale = (float)(1UL << (bit_width - 1));
    return (val * g_range) / half_scale;
}

static float lsb_to_dps(int16_t val, float dps, uint8_t bit_width)
{
    float half_scale = (float)(1UL << (bit_width - 1));
    return (dps / half_scale) * val;
}

static int8_t set_accel_gyro_config(struct bmi3_dev *dev)
{
    int8_t rslt;
    struct bmi3_sens_config config[2];
    struct bmi3_map_int map_int = {0};

    config[0].type = BMI323_ACCEL;
    config[1].type = BMI323_GYRO;

    rslt = bmi323_get_sensor_config(config, 2, dev);
    bmi3_error_codes_print_result("bmi323_get_sensor_config", rslt);

    if (rslt == BMI323_OK)
    {
        map_int.acc_drdy_int = BMI3_INT1;
        map_int.gyr_drdy_int = BMI3_INT1;
        map_int.temp_drdy_int = BMI3_INT1;

        rslt = bmi323_map_interrupt(map_int, dev);
        bmi3_error_codes_print_result("bmi323_map_interrupt", rslt);

        if (rslt == BMI323_OK)
        {
            config[0].cfg.acc.odr = BMI3_ACC_ODR_100HZ;
            config[0].cfg.acc.range = BMI3_ACC_RANGE_2G;
            config[0].cfg.acc.bwp = BMI3_ACC_BW_ODR_QUARTER;
            config[0].cfg.acc.avg_num = BMI3_ACC_AVG1;
            config[0].cfg.acc.acc_mode = BMI3_ACC_MODE_NORMAL;

            config[1].cfg.gyr.odr = BMI3_GYR_ODR_100HZ;
            config[1].cfg.gyr.range = BMI3_GYR_RANGE_2000DPS;
            config[1].cfg.gyr.bwp = BMI3_GYR_BW_ODR_HALF;
            config[1].cfg.gyr.gyr_mode = BMI3_GYR_MODE_NORMAL;
            config[1].cfg.gyr.avg_num = BMI3_GYR_AVG1;

            rslt = bmi323_set_sensor_config(config, 2, dev);
            bmi3_error_codes_print_result("bmi323_set_sensor_config", rslt);
        }
    }

    return rslt;
}

int main(void)
{
    struct bmi3_dev dev = {0};
    int8_t rslt;
    struct bmi3_sensor_data sensor_data[3] = {0};
    uint16_t int_status = 0;
    float acc_x, acc_y, acc_z;
    float gyr_x, gyr_y, gyr_z;
    float temperature_value;
    uint16_t count = 0;

    systick_config();
    dwt_init();
    gd_eval_com_init(EVAL_COM0);

    printf("\r\n========================================\r\n");
    printf("  BMI323 IMU Demo (SPI0)\r\n");
    printf("  SCK=PA5  MISO=PA6  MOSI=PA7  CS=PA4\r\n");
    printf("========================================\r\n\r\n");

    rslt = bmi3_interface_init(&dev, BMI3_SPI_INTF);
    bmi3_error_codes_print_result("bmi3_interface_init", rslt);

    rslt = bmi323_init(&dev);
    bmi3_error_codes_print_result("bmi323_init", rslt);

    if (rslt == BMI323_OK)
    {
        printf("BMI323 found! chip_id=0x%02X\r\n", dev.chip_id);

        rslt = set_accel_gyro_config(&dev);

        if (rslt == BMI323_OK)
        {
            sensor_data[0].type = BMI323_ACCEL;
            sensor_data[1].type = BMI323_GYRO;
            sensor_data[2].type = BMI323_TEMP;

            printf("\r\nIdx,  AccX(g),  AccY(g),  AccZ(g),  GyrX(dps), GyrY(dps), GyrZ(dps),  Temp(C)\r\n");
            printf("----,--------,--------,--------,---------,---------,---------,--------\r\n");

            while (count < SAMPLE_LIMIT)
            {
                rslt = bmi323_get_int1_status(&int_status, &dev);
                if (rslt != BMI323_OK)
                    continue;

                if ((int_status & BMI3_INT_STATUS_ACC_DRDY) &&
                    (int_status & BMI3_INT_STATUS_GYR_DRDY) &&
                    (int_status & BMI3_INT_STATUS_TEMP_DRDY))
                {
                    rslt = bmi323_get_sensor_data(sensor_data, 3, &dev);
                    bmi3_error_codes_print_result("bmi323_get_sensor_data", rslt);

                    if (rslt != BMI323_OK)
                        continue;

                    acc_x = lsb_to_g(sensor_data[0].sens_data.acc.x, 2.0f, dev.resolution);
                    acc_y = lsb_to_g(sensor_data[0].sens_data.acc.y, 2.0f, dev.resolution);
                    acc_z = lsb_to_g(sensor_data[0].sens_data.acc.z, 2.0f, dev.resolution);

                    gyr_x = lsb_to_dps(sensor_data[1].sens_data.gyr.x, 2000.0f, 16);
                    gyr_y = lsb_to_dps(sensor_data[1].sens_data.gyr.y, 2000.0f, 16);
                    gyr_z = lsb_to_dps(sensor_data[1].sens_data.gyr.z, 2000.0f, 16);

                    temperature_value = ((float)((int16_t)sensor_data[2].sens_data.temp.temp_data) / 512.0f) + 23.0f;

                    printf("%4u, %7.3f, %7.3f, %7.3f, %8.2f, %8.2f, %8.2f, %7.2f\r\n",
                           count, acc_x, acc_y, acc_z, gyr_x, gyr_y, gyr_z, temperature_value);

                    count++;
                }
            }

            printf("\r\nDemo complete (%u samples)\r\n", SAMPLE_LIMIT);
        }
    }
    else
    {
        printf("BMI323 init failed (check wiring)\r\n");
    }

    bmi3_coines_deinit();

    while (1)
        ;
}
