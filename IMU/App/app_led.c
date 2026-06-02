#include "app_led.h"
#include "board/board.h"

static uint8_t inited = 0;

void led_init(void)
{
    board_led_init();
    board_led_off();
    inited = 1;
}

void led_on(void)
{
    if (!inited) led_init();
    board_led_on();
}

void led_off(void)
{
    if (!inited) led_init();
    board_led_off();
}

void led_toggle(void)
{
    if (!inited) led_init();
    board_led_toggle();
}
