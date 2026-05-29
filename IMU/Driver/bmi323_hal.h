#pragma once
#include "bmi3.h"
#include <stdint.h>

#define BMI3_BURST_LEN  14U  /* ACC_X to TEMP (0x03-0x10) */

typedef struct {
    int16_t acc_x, acc_y, acc_z;
    int16_t gyr_x, gyr_y, gyr_z;
    int16_t temp;
} bmi3_raw_data_t;

int8_t bmi3_interface_init(struct bmi3_dev *dev, int8_t intf);
void bmi3_error_codes_print_result(const char api_name[], int8_t rslt);
void bmi3_coines_deinit(void);
int8_t bmi3_read_all(struct bmi3_dev *dev, bmi3_raw_data_t *out);
