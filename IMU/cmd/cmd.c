#include <stdio.h>
#include "cmd.h"
#include "cmd_sys.h"
#include "cmd_led.h"
#include "cmd_imu.h"
#include "core_debug.h"

#define CMD_LINE_BUF 256
#define CMD_MAX_ARGS 16

static struct
{
    char buf[CMD_LINE_BUF];
    uint32_t len;
} line_buf;

const cmd_entry_t cmd_table[] = {
    {"PING",   "Heartbeat",             cmd_ping},
    {"HELP",   "List all commands",     cmd_help},
    {"STATUS", "System info",           cmd_status},
    {"ECHO",   "Echo <text>",           cmd_echo},
    {"RESET",  "Software reset MCU",    cmd_reset},
    {"LED",    "LED ON|OFF",            cmd_led},
    {"IMU",    "IMU ID|ACC|GYRO|ALL",   cmd_imu},
    {"BMP",    "BMP [CAL]",             cmd_bmp},
    {"STREAM", "STREAM <hz>",           cmd_stream},
    {"STOP",   "Stop streaming",        cmd_stop},
    {NULL, NULL, NULL}};

static void cmd_exec(char *line, cmd_io_t *io)
{
    char *argv[CMD_MAX_ARGS];
    int argc = 0;
    char *p = line;

    printf("[CMD] recv: \"%s\"\r\n", line);

    while (*p && argc < CMD_MAX_ARGS)
    {
        while (*p == ' ')
            p++;
        if (!*p)
            break;
        argv[argc++] = p;
        while (*p && *p != ' ')
            p++;
        if (*p)
            *p++ = '\0';
    }

    if (argc == 0)
        return;

    for (int i = 0; cmd_table[i].name; i++)
    {
        if (strcmp(argv[0], cmd_table[i].name) == 0)
        {
            cmd_err_t err = cmd_table[i].handler(argc, argv, io);
            if (err != CMD_OK)
            {
                char buf[32];
                int n = snprintf(buf, sizeof(buf), "ERR %d\r\n", (int)err);
                io->write((const uint8_t *)buf, n);
                printf("[CMD] %s -> ERR %d\r\n", argv[0], (int)err);
            } else {
                printf("[CMD] %s -> OK\r\n", argv[0]);
            }
            return;
        }
    }

    io->write((const uint8_t *)"ERR 1 unknown command\r\n", 23);
    printf("[CMD] unknown: \"%s\"\r\n", argv[0]);
}

void cmd_dispatch(const char *data, uint32_t len, cmd_io_t *io)
{
    for (uint32_t i = 0; i < len; i++)
    {
        char c = data[i];
        if (c == '\n')
        {
            line_buf.buf[line_buf.len] = '\0';
            if (line_buf.len > 0 && line_buf.buf[line_buf.len - 1] == '\r')
                line_buf.buf[--line_buf.len] = '\0';
            cmd_exec(line_buf.buf, io);
            line_buf.len = 0;
        }
        else if (line_buf.len < CMD_LINE_BUF - 1)
        {
            line_buf.buf[line_buf.len++] = c;
        }
    }
}
