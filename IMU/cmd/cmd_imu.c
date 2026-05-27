#include <stdio.h>
#include "cmd_imu.h"
#include "imu.h"

static cmd_err_t cmd_get_imu(int argc, char **argv, cmd_io_t *io)
{
    imu10_t s;
    imu10_read(&s);

    char hdr[64];
    int hdr_len = snprintf(hdr, sizeof(hdr), "OK BIN imu10 1 %zu\r\n", sizeof(s));

    uint8_t buf[64 + sizeof(s)];
    memcpy(buf, hdr, hdr_len);
    memcpy(buf + hdr_len, &s, sizeof(s));

    uint32_t total = hdr_len + sizeof(s);
    printf("[IMU] send %u bytes (hdr=%d + payload=%zu)\r\n", (unsigned)total, hdr_len, sizeof(s));

    io->write(buf, total);
    printf("[IMU] write done\r\n");
    return CMD_OK;
}

cmd_err_t cmd_get(int argc, char **argv, cmd_io_t *io)
{
    if (argc < 2) {
        io->write((const uint8_t *)"ERR 2 need: GET IMU\r\n", 21);
        return CMD_ERR_ARGS;
    }
    if (strcmp(argv[1], "IMU") == 0)
        return cmd_get_imu(argc - 1, argv + 1, io);

    io->write((const uint8_t *)"ERR 2 unknown GET type\r\n", 24);
    return CMD_ERR_ARGS;
}
