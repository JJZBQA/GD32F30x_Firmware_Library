#include "ch.h"
#include "main_threads.h"
#include "app_led.h"
#include <stdio.h>

/* Stub mutexes for driver modules that are still in the build but unused */
mutex_t spi_mtx;
mutex_t i2c_mtx;

THD_WORKING_AREA(wa_blink, 256);
THD_WORKING_AREA(wa_info, 384);

void blink_print_thread(void *arg)
{
    (void)arg;
    chRegSetThreadName("blink");
    uint32_t count = 0;
    while (true)
    {
        led_toggle();
        printf("[blink] count=%lu tick=%lu\r\n",
               (unsigned long)count++,
               (unsigned long)chVTGetSystemTimeX());
        chThdSleepMilliseconds(500);
    }
}

void info_thread(void *arg)
{
    (void)arg;
    chRegSetThreadName("info");
    uint32_t count = 0;
    while (true)
    {
        printf("[info]  count=%lu sysclk=%lu uptime=%lus\r\n",
               (unsigned long)count++,
               (unsigned long)rcu_clock_freq_get(CK_SYS),
               (unsigned long)(chVTGetSystemTimeX() / CH_CFG_ST_FREQUENCY));
        chThdSleepMilliseconds(2000);
    }
}
