#include "hp206w.h"
#include "sw_i2c1.h"
#include "systick.h"

#define HP20X_SOFT_RST        0x06
#define HP20X_READ_PT         0x10
#define HP20X_READ_A          0x31
#define HP20X_WR_CONVERT_CMD  0x40
#define HP20X_CONVERT_OSR1024 (2 << 2)

void hp206w_init(void)
{
    sw_i2c1_write_cmd(HP206W_ADDR, HP20X_SOFT_RST);
    delay_1ms(30);
}

uint8_t hp206w_read(double *pressure, double *altitude, double *temp)
{
    uint8_t buf[6];

    if (!sw_i2c1_write_cmd(HP206W_ADDR, HP20X_WR_CONVERT_CMD | HP20X_CONVERT_OSR1024)) {
        sw_i2c1_reset();
        return 0;
    }
    delay_1ms(74);

    if (!sw_i2c1_write_cmd(HP206W_ADDR, HP20X_READ_PT)) {
        sw_i2c1_reset();
        return 0;
    }

    if (!sw_i2c1_read(HP206W_ADDR, buf, 6)) {
        sw_i2c1_reset();
        return 0;
    }

    long t_raw = ((long)buf[0] << 16) | ((long)buf[1] << 8) | buf[2];
    if (t_raw > 0x7FFFFF) t_raw -= 16777216L;
    *temp = (double)t_raw / 100.0;

    long p_raw = ((long)buf[3] << 16) | ((long)buf[4] << 8) | buf[5];
    *pressure = (double)p_raw / 100.0;

    if (!sw_i2c1_write_cmd(HP206W_ADDR, HP20X_READ_A)) {
        sw_i2c1_reset();
        return 0;
    }

    if (!sw_i2c1_read(HP206W_ADDR, buf, 3)) {
        sw_i2c1_reset();
        return 0;
    }

    long a_raw = ((long)buf[0] << 16) | ((long)buf[1] << 8) | buf[2];
    if (a_raw > 0x7FFFFF) a_raw -= 16777216L;
    *altitude = (double)a_raw / 100.0;

    return 1;
}