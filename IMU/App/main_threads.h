#pragma once
#include "ch.h"

extern THD_WORKING_AREA(wa_blink, 256);
extern THD_WORKING_AREA(wa_fusion, 4096);
extern THD_WORKING_AREA(wa_fusion_eskf, 8192);
extern THD_WORKING_AREA(wa_imu_print, 4096);
extern THD_WORKING_AREA(wa_flashdb_demo, 1024);

void blink_print_thread(void *arg);
void sensor_fusion_thread(void *arg);
void sensor_fusion_eskf_thread(void *arg);
void imu_print_thread(void *arg);