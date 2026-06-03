#include "gd32f30x.h"
#include "systick.h"
#include "board/board.h"
#include "bmi323.h"
#include "bmi323_hal.h"
#include "core_debug.h"
#include <stdio.h>
#include <math.h>

#define SAMPLE_LIMIT  500

static int8_t set_accel_gyro_config_with_int(struct bmi3_dev *dev)
{
    int8_t rslt;
    struct bmi3_map_int map_int = { 0 };

    rslt = bmi323_set_accel_gyro_config(dev, BMI3_ACC_ODR_100HZ, BMI3_GYR_ODR_100HZ);
    if (rslt != BMI323_OK) return rslt;

    map_int.acc_drdy_int = BMI3_INT1;
    map_int.gyr_drdy_int = BMI3_INT1;
    map_int.temp_drdy_int = BMI3_INT1;
    rslt = bmi323_map_interrupt(map_int, dev);
    return rslt;
}

int main(void)
{
    struct bmi3_dev dev = { 0 };
    int8_t rslt;
    uint16_t int_status = 0;
    uint16_t count = 0;
    bmi3_raw_data_t raw;
    float acc_x, acc_y, acc_z;
    float gyr_x, gyr_y, gyr_z;
    float temperature_value;

    systick_config();
    dwt_init();
    board_dbg_uart_init();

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

        rslt = set_accel_gyro_config_with_int(&dev);

        if (rslt == BMI323_OK)
        {
            printf("\r\nIdx,  AccX(g),  AccY(g),  AccZ(g),  GyrX(dps), GyrY(dps), GyrZ(dps),  Temp(C)\r\n");
            printf("----,--------,--------,--------,---------,---------,---------,--------\r\n");

            while (count < SAMPLE_LIMIT)
            {
                rslt = bmi323_get_int1_status(&int_status, &dev);
                if (rslt != BMI323_OK) continue;

                if ((int_status & BMI3_INT_STATUS_ACC_DRDY) &&
                    (int_status & BMI3_INT_STATUS_GYR_DRDY) &&
                    (int_status & BMI3_INT_STATUS_TEMP_DRDY))
                {
                    rslt = bmi3_read_all(&dev, &raw);
                    bmi3_error_codes_print_result("bmi3_read_all", rslt);
                    if (rslt != BMI3_OK) continue;

                    acc_x = bmi323_lsb_to_g(raw.acc_x, BMI323_DEFAULT_ACC_RANGE, dev.resolution);
                    acc_y = bmi323_lsb_to_g(raw.acc_y, BMI323_DEFAULT_ACC_RANGE, dev.resolution);
                    acc_z = bmi323_lsb_to_g(raw.acc_z, BMI323_DEFAULT_ACC_RANGE, dev.resolution);

                    gyr_x = bmi323_lsb_to_dps(raw.gyr_x, BMI323_DEFAULT_GYR_RANGE, BMI323_SENSOR_BIT_WIDTH);
                    gyr_y = bmi323_lsb_to_dps(raw.gyr_y, BMI323_DEFAULT_GYR_RANGE, BMI323_SENSOR_BIT_WIDTH);
                    gyr_z = bmi323_lsb_to_dps(raw.gyr_z, BMI323_DEFAULT_GYR_RANGE, BMI323_SENSOR_BIT_WIDTH);

                    temperature_value = ((float)raw.temp / 512.0f) + 23.0f;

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

    while (1);
}
