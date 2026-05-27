#ifndef CMD_SYS_H
#define CMD_SYS_H

#include "cmd.h"

cmd_err_t cmd_ping(int argc, char **argv, cmd_io_t *io);
cmd_err_t cmd_help(int argc, char **argv, cmd_io_t *io);
cmd_err_t cmd_status(int argc, char **argv, cmd_io_t *io);
cmd_err_t cmd_echo(int argc, char **argv, cmd_io_t *io);
cmd_err_t cmd_reset(int argc, char **argv, cmd_io_t *io);

#endif
