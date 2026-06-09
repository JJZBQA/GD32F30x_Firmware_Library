#include "ch.h"
#include "main_threads.h"
#include "app_led.h"
#include <stdio.h>
#include "Driver/timer5.h"

THD_WORKING_AREA(wa_blink, 256);
THD_WORKING_AREA(wa_fusion, 4096);
THD_WORKING_AREA(wa_fusion_eskf, 8192);
THD_WORKING_AREA(wa_imu_print, 4096);

void blink_print_thread(void *arg)
{
    (void)arg;
    chRegSetThreadName("blink");
    systime_t wake_time = chVTGetSystemTimeX();
    while (true)
    {
        wake_time = chVTGetSystemTimeX();
        led_toggle();
        chThdSleepUntilWindowed(wake_time, wake_time + TIME_MS2I(500));
    }
}