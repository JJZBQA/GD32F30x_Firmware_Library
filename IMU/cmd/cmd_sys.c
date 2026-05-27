#include "cmd_sys.h"
#include "systick.h"

extern const cmd_entry_t cmd_table[];

cmd_err_t cmd_ping(int argc, char **argv, cmd_io_t *io)
{
    io->write((const uint8_t *)"OK PONG\r\n", 9);
    return CMD_OK;
}

cmd_err_t cmd_help(int argc, char **argv, cmd_io_t *io)
{
    char buf[256];
    int pos = snprintf(buf, sizeof(buf), "OK");
    for (int i = 0; cmd_table[i].name; i++)
        pos += snprintf(buf + pos, sizeof(buf) - pos, " %s", cmd_table[i].name);
    pos += snprintf(buf + pos, sizeof(buf) - pos, "\r\n");
    io->write((const uint8_t *)buf, pos);
    return CMD_OK;
}

cmd_err_t cmd_status(int argc, char **argv, cmd_io_t *io)
{
    uint32_t sysclk = rcu_clock_freq_get(CK_SYS);
    uint32_t ms = systick_get_ms();
    char buf[128];
    int n = snprintf(buf, sizeof(buf), "OK sysclk=%lu uptime=%lus\r\n",
                     (unsigned long)sysclk, (unsigned long)(ms / 1000));
    io->write((const uint8_t *)buf, n);
    return CMD_OK;
}

cmd_err_t cmd_echo(int argc, char **argv, cmd_io_t *io)
{
    if (argc < 2) {
        io->write((const uint8_t *)"ERR 2\r\n", 7);
        return CMD_ERR_ARGS;
    }
    char buf[256];
    int pos = snprintf(buf, sizeof(buf), "OK");
    for (int i = 1; i < argc; i++)
        pos += snprintf(buf + pos, sizeof(buf) - pos, " %s", argv[i]);
    pos += snprintf(buf + pos, sizeof(buf) - pos, "\r\n");
    io->write((const uint8_t *)buf, pos);
    return CMD_OK;
}

cmd_err_t cmd_reset(int argc, char **argv, cmd_io_t *io)
{
    io->write((const uint8_t *)"OK\r\n", 4);
    NVIC_SystemReset();
    return CMD_OK;
}
