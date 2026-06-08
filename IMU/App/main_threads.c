#include "ch.h"
#include "main_threads.h"
#include "app_led.h"
#include <stdio.h>

THD_WORKING_AREA(wa_blink, 256);
THD_WORKING_AREA(wa_fusion, 4096);
THD_WORKING_AREA(wa_fusion_eskf, 8192);
THD_WORKING_AREA(wa_imu_print, 4096);

void blink_print_thread(void *arg)
{
    (void)arg;
    chRegSetThreadName("blink");
    while (true)
    {
        led_toggle();
        chThdSleepMilliseconds(500);
    }
}