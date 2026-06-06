#pragma once
#include "bmi3.h"
#include <stdint.h>

#define BMI3_BURST_LEN             14U
#define BMI323_DEFAULT_ACC_RANGE   2.0f
#define BMI323_DEFAULT_GYR_RANGE   2000.0f
#define BMI323_SENSOR_BIT_WIDTH    16

typedef struct {
    int16_t acc_x, acc_y, acc_z;
    int16_t gyr_x, gyr_y, gyr_z;
    int16_t temp;
} bmi3_raw_data_t;

int8_t bmi3_interface_init(struct bmi3_dev *dev, int8_t intf);
void bmi3_error_codes_print_result(const char api_name[], int8_t rslt);
void bmi3_coines_deinit(void);
int8_t bmi3_read_all(struct bmi3_dev *dev, bmi3_raw_data_t *out);

int8_t bmi323_set_accel_gyro_config(struct bmi3_dev *dev,
         uint8_t acc_odr, uint8_t gyr_odr);
int8_t bmi323_set_accel_gyro_config_ranged(struct bmi3_dev *dev,
         uint8_t acc_odr, uint8_t gyr_odr, uint8_t acc_range, uint8_t gyr_range);
float bmi323_lsb_to_g(int16_t val, float g_range, uint8_t bit_width);
float bmi323_lsb_to_dps(int16_t val, float dps_range, uint8_t bit_width);
float bmi323_lsb_to_radps(int16_t val, float dps_range, uint8_t bit_width);
