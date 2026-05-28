#pragma once
#include "bmi3.h"

int8_t bmi3_interface_init(struct bmi3_dev *dev, int8_t intf);
void bmi3_error_codes_print_result(const char api_name[], int8_t rslt);
void bmi3_coines_deinit(void);
