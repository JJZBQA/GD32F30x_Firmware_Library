#include "cmd_led.h"
#include "app_led.h"

cmd_err_t cmd_led(int argc, char **argv, cmd_io_t *io)
{
    if (argc < 2) {
        io->write((const uint8_t *)"ERR 2 need: LED ON|OFF\r\n", 24);
        return CMD_ERR_ARGS;
    }

    if (strcmp(argv[1], "ON") == 0) {
        led_on();
        io->write((const uint8_t *)"OK\r\n", 4);
    } else if (strcmp(argv[1], "OFF") == 0) {
        led_off();
        io->write((const uint8_t *)"OK\r\n", 4);
    } else {
        io->write((const uint8_t *)"ERR 2 need: LED ON|OFF\r\n", 24);
        return CMD_ERR_ARGS;
    }
    return CMD_OK;
}
