#ifndef CMD_IMU_H
#define CMD_IMU_H

#include "cmd.h"
#include "bmi323_hal.h"
#include "bmp280_hal.h"
#include <stdint.h>

typedef struct {
    uint8_t active;
    uint32_t hz;
    uint64_t last_us;
    uint32_t frame;
    uint32_t bmp_div;
    float gyr_bias_x, gyr_bias_y, gyr_bias_z;
} stream_state_t;

extern stream_state_t g_stream;
extern struct bmi3_dev bmi_dev;
extern bmp280_hal_t bmp_ctx;

cmd_err_t cmd_imu(int argc, char **argv, cmd_io_t *io);
cmd_err_t cmd_bmp(int argc, char **argv, cmd_io_t *io);
cmd_err_t cmd_stream(int argc, char **argv, cmd_io_t *io);
cmd_err_t cmd_stop(int argc, char **argv, cmd_io_t *io);

void imu_hal_init(void);
void bmp_hal_init(void);
void stream_poll(void);

#endif
