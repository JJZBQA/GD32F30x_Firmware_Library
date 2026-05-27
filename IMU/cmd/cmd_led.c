#include "cmd_led.h"

cmd_err_t cmd_led(int argc, char **argv, cmd_io_t *io)
{
    if (argc < 2) {
        io->write((const uint8_t *)"ERR 2 need: LED ON|OFF\r\n", 24);
        return CMD_ERR_ARGS;
    }

    static uint8_t gpio_inited = 0;
    if (!gpio_inited) {
        rcu_periph_clock_enable(RCU_GPIOC);
        gpio_init(GPIOC, GPIO_MODE_OUT_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_13);
        gpio_bit_set(GPIOC, GPIO_PIN_13);
        gpio_inited = 1;
    }

    if (strcmp(argv[1], "ON") == 0) {
        gpio_bit_reset(GPIOC, GPIO_PIN_13);
        io->write((const uint8_t *)"OK\r\n", 4);
    } else if (strcmp(argv[1], "OFF") == 0) {
        gpio_bit_set(GPIOC, GPIO_PIN_13);
        io->write((const uint8_t *)"OK\r\n", 4);
    } else {
        io->write((const uint8_t *)"ERR 2 need: LED ON|OFF\r\n", 24);
        return CMD_ERR_ARGS;
    }
    return CMD_OK;
}
