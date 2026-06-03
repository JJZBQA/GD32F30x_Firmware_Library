#pragma once
#include "ch.h"

extern THD_WORKING_AREA(wa_blink, 256);
extern THD_WORKING_AREA(wa_bmp280, 1024);
extern THD_WORKING_AREA(wa_bmi323, 3072);

void blink_print_thread(void *arg);
void bmp280_thread(void *arg);
void bmi323_thread(void *arg);
