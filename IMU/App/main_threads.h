#pragma once
#include "ch.h"

extern THD_WORKING_AREA(wa_blink, 256);
extern THD_WORKING_AREA(wa_fusion, 4096);

void blink_print_thread(void *arg);
void sensor_fusion_thread(void *arg);