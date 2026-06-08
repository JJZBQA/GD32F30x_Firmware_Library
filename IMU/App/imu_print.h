#pragma once
#include "ch.h"

extern THD_WORKING_AREA(wa_imu_print, 2048);

void imu_print_thread(void *arg);
