#pragma once
#include "ch.h"

extern THD_WORKING_AREA(wa_blink, 256);
extern THD_WORKING_AREA(wa_info, 384);

void blink_print_thread(void *arg);
void info_thread(void *arg);
