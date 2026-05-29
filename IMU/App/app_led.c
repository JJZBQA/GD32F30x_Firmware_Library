#include "app_led.h"
#include "gd32f303CB_eval.h"

static uint8_t inited = 0;

void led_init(void)
{
    gd_eval_led_init(USER_LED);
    gd_eval_led_off(USER_LED);
    inited = 1;
}

void led_on(void)
{
    if (!inited) led_init();
    gd_eval_led_on(USER_LED);
}

void led_off(void)
{
    if (!inited) led_init();
    gd_eval_led_off(USER_LED);
}
