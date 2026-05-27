#ifndef CMD_H
#define CMD_H

#include "gd32f30x.h"
#include <string.h>
#include <stdio.h>

typedef struct {
    void (*write)(const uint8_t *data, uint32_t len);
} cmd_io_t;

typedef enum {
    CMD_OK = 0,
    CMD_ERR_UNKNOWN = 1,
    CMD_ERR_ARGS = 2,
    CMD_ERR_INTERNAL = 3,
    CMD_ERR_BUSY = 4
} cmd_err_t;

typedef struct {
    const char *name;
    const char *help;
    cmd_err_t (*handler)(int argc, char **argv, cmd_io_t *io);
} cmd_entry_t;

void cmd_dispatch(const char *data, uint32_t len, cmd_io_t *io);

#endif
