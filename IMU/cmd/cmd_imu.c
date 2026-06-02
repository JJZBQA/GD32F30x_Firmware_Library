#include <stdio.h>
#include <stdlib.h>
#include "cmd_imu.h"
#include "bmi323.h"
#include "hw_i2c.h"
#include "altitude.h"
#include "systick.h"
#include "core_debug.h"
#include "app_led.h"

/* ------------------------------------------------------------------ */
/*  Conversions (from main.c)                                         */
/* ------------------------------------------------------------------ */
static float lsb_to_g(int16_t val, float g_range, uint8_t bit_width)
{
    float half_scale = (float)(1UL << (bit_width - 1));
    return (val * g_range) / half_scale;
}
static float lsb_to_dps(int16_t val, float dps, uint8_t bit_width)
{
    float half_scale = (float)(1UL << (bit_width - 1));
    return (dps / half_scale) * val;
}

/* ------------------------------------------------------------------ */
/*  Global state                                                      */
/* ------------------------------------------------------------------ */
struct bmi3_dev bmi_dev;
bmp280_hal_t bmp_ctx;
static uint8_t bmi_initialized = 0;
static uint8_t bmp_enabled = 0;

stream_state_t g_stream = {0};

/* ------------------------------------------------------------------ */
/*  Initialisation helpers (called from main.c)                       */
/* ------------------------------------------------------------------ */
void imu_hal_init(void)
{
    int8_t rslt;

    rslt = bmi3_interface_init(&bmi_dev, BMI3_SPI_INTF);
    if (rslt != BMI3_OK)
    {
        printf("[BMI] interface init failed\r\n");
        return;
    }

    rslt = bmi323_init(&bmi_dev);
    if (rslt != BMI3_OK)
    {
        printf("[BMI] init failed (check wiring)\r\n");
        return;
    }

    printf("[BMI] found chip_id=0x%02X\r\n", bmi_dev.chip_id);

    struct bmi3_sens_config config[2];
    config[0].type = BMI323_ACCEL;
    config[1].type = BMI323_GYRO;
    bmi323_get_sensor_config(config, 2, &bmi_dev);

    config[0].cfg.acc.odr = BMI3_ACC_ODR_100HZ;
    config[0].cfg.acc.range = BMI3_ACC_RANGE_2G;
    config[0].cfg.acc.bwp = BMI3_ACC_BW_ODR_QUARTER;
    config[0].cfg.acc.avg_num = BMI3_ACC_AVG1;
    config[0].cfg.acc.acc_mode = BMI3_ACC_MODE_NORMAL;

    config[1].cfg.gyr.odr = BMI3_GYR_ODR_100HZ;
    config[1].cfg.gyr.range = BMI3_GYR_RANGE_2000DPS;
    config[1].cfg.gyr.bwp = BMI3_GYR_BW_ODR_HALF;
    config[1].cfg.gyr.gyr_mode = BMI3_GYR_MODE_NORMAL;
    config[1].cfg.gyr.avg_num = BMI3_GYR_AVG1;

    bmi323_set_sensor_config(config, 2, &bmi_dev);

    struct bmi3_accel_foc_g_value g_val = {0, 0, 1, 1};
    bmi323_perform_accel_foc(&g_val, &bmi_dev);
    printf("[BMI] accel FOC done\r\n");

    delay_1ms(100);

    uint32_t n_samples = 200;
    int64_t gx_sum = 0, gy_sum = 0, gz_sum = 0;
    for (uint32_t i = 0; i < n_samples; i++) {
        bmi3_raw_data_t raw;
        bmi3_read_all(&bmi_dev, &raw);
        gx_sum += raw.gyr_x;
        gy_sum += raw.gyr_y;
        gz_sum += raw.gyr_z;
        delay_1ms(10);
    }
    g_stream.gyr_bias_x = (float)gx_sum / (float)n_samples;
    g_stream.gyr_bias_y = (float)gy_sum / (float)n_samples;
    g_stream.gyr_bias_z = (float)gz_sum / (float)n_samples;
    printf("[BMI] gyro bias x=%d y=%d z=%d\r\n",
           (int)g_stream.gyr_bias_x, (int)g_stream.gyr_bias_y, (int)g_stream.gyr_bias_z);

    bmi_initialized = 1;
}

void bmp_hal_init(void)
{
    uint8_t found[127], count = 0;
    hw_i2c_init();
    delay_1ms(10);
    hw_i2c_scan(found, &count);

    uint8_t addr = 0;
    for (uint8_t i = 0; i < count; i++)
    {
        uint8_t id;
        if (hw_i2c_bus_read(found[i], 0xD0, &id, 1) == 0 && id == 0x58)
        {
            addr = found[i];
            break;
        }
    }

    if (addr == 0)
    {
        printf("[BMP] not found on I2C bus\r\n");
        return;
    }

    if (bmp280_hal_init(&bmp_ctx, addr) == 0)
    {
        bmp_enabled = 1;
        delay_1ms(50);
        bmp280_hal_set_ref(&bmp_ctx);
    }
}

/* ------------------------------------------------------------------ */
/*  Sample one line (used by STREAM and IMU ALL)                      */
/* ------------------------------------------------------------------ */
static void sample_and_print(uint64_t timestamp, uint32_t frame)
{
    bmi3_raw_data_t raw;
    float acc[3], gyr[3], temp_c;
    float pres = 0, bmp_temp = 0, alt = 0;

    bmi3_read_all(&bmi_dev, &raw);

    acc[0] = lsb_to_g(raw.acc_x, 2.0f, bmi_dev.resolution);
    acc[1] = lsb_to_g(raw.acc_y, 2.0f, bmi_dev.resolution);
    acc[2] = lsb_to_g(raw.acc_z, 2.0f, bmi_dev.resolution);
    gyr[0] = lsb_to_dps(raw.gyr_x, 2000.0f, 16) - g_stream.gyr_bias_x * 2000.0f / 32768.0f;
    gyr[1] = lsb_to_dps(raw.gyr_y, 2000.0f, 16) - g_stream.gyr_bias_y * 2000.0f / 32768.0f;
    gyr[2] = lsb_to_dps(raw.gyr_z, 2000.0f, 16) - g_stream.gyr_bias_z * 2000.0f / 32768.0f;
    temp_c = ((float)raw.temp / 512.0f) + 23.0f;

    if (bmp_enabled) {
        g_stream.bmp_div++;
        if (g_stream.bmp_div >= 10) {
            g_stream.bmp_div = 0;
            bmp280_hal_read(&bmp_ctx, &pres, &bmp_temp);
            alt = altitude_abs(pres) - bmp_ctx.ref_altitude_m;
        }
    }

    printf("%u,%llu,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f\r\n",
           frame, (unsigned long long)timestamp,
           acc[0], acc[1], acc[2],
           gyr[0], gyr[1], gyr[2],
           temp_c, pres, bmp_temp, alt);
}

/* ------------------------------------------------------------------ */
/*  Individual sample commands                                        */
/* ------------------------------------------------------------------ */
static cmd_err_t cmd_imu_id(int argc, char **argv, cmd_io_t *io)
{
    if (!bmi_initialized)
    {
        io->write((const uint8_t *)"ERR 3 BMI not init\r\n", 20);
        return CMD_ERR_INTERNAL;
    }
    char buf[32];
    int n = snprintf(buf, sizeof(buf), "OK chip_id=0x%04X\r\n", bmi_dev.chip_id);
    io->write((const uint8_t *)buf, n);
    return CMD_OK;
}

static cmd_err_t cmd_imu_acc(int argc, char **argv, cmd_io_t *io)
{
    if (!bmi_initialized)
    {
        io->write((const uint8_t *)"ERR 3 BMI not init\r\n", 20);
        return CMD_ERR_INTERNAL;
    }
    uint32_t n = 1;
    if (argc > 1)
        n = (uint32_t)atol(argv[1]);
    if (n == 0 || n > 10000)
    {
        io->write((const uint8_t *)"ERR 2 n=1..10000\r\n", 18);
        return CMD_ERR_ARGS;
    }

    char hdr[64];
    int hl = snprintf(hdr, sizeof(hdr), "OK frame,us,ax,ay,az\r\n");
    io->write((const uint8_t *)hdr, hl);

    for (uint32_t i = 0; i < n; i++)
    {
        uint64_t ts = dwt_timestamp_us();
        bmi3_raw_data_t raw;
        bmi3_read_all(&bmi_dev, &raw);
        float ax = lsb_to_g(raw.acc_x, 2.0f, bmi_dev.resolution);
        float ay = lsb_to_g(raw.acc_y, 2.0f, bmi_dev.resolution);
        float az = lsb_to_g(raw.acc_z, 2.0f, bmi_dev.resolution);
        char line[80];
        int ll = snprintf(line, sizeof(line), "%u,%llu,%.3f,%.3f,%.3f\r\n", i, (unsigned long long)ts, ax, ay, az);
        io->write((const uint8_t *)line, ll);
    }
    return CMD_OK;
}

static cmd_err_t cmd_imu_gyro(int argc, char **argv, cmd_io_t *io)
{
    if (!bmi_initialized)
    {
        io->write((const uint8_t *)"ERR 3 BMI not init\r\n", 20);
        return CMD_ERR_INTERNAL;
    }
    uint32_t n = 1;
    if (argc > 1)
        n = (uint32_t)atol(argv[1]);
    if (n == 0 || n > 10000)
    {
        io->write((const uint8_t *)"ERR 2 n=1..10000\r\n", 18);
        return CMD_ERR_ARGS;
    }

    char hdr[64];
    int hl = snprintf(hdr, sizeof(hdr), "OK frame,us,gx,gy,gz\r\n");
    io->write((const uint8_t *)hdr, hl);

    for (uint32_t i = 0; i < n; i++)
    {
        uint64_t ts = dwt_timestamp_us();
        bmi3_raw_data_t raw;
        bmi3_read_all(&bmi_dev, &raw);
        float gx = lsb_to_dps(raw.gyr_x, 2000.0f, 16);
        float gy = lsb_to_dps(raw.gyr_y, 2000.0f, 16);
        float gz = lsb_to_dps(raw.gyr_z, 2000.0f, 16);
        char line[80];
        int ll = snprintf(line, sizeof(line), "%u,%llu,%.2f,%.2f,%.2f\r\n", i, (unsigned long long)ts, gx, gy, gz);
        io->write((const uint8_t *)line, ll);
    }
    return CMD_OK;
}

static cmd_err_t cmd_imu_all(int argc, char **argv, cmd_io_t *io)
{
    if (!bmi_initialized)
    {
        io->write((const uint8_t *)"ERR 3 BMI not init\r\n", 20);
        return CMD_ERR_INTERNAL;
    }
    uint32_t n = 1;
    if (argc > 1)
        n = (uint32_t)atol(argv[1]);
    if (n == 0 || n > 10000)
    {
        io->write((const uint8_t *)"ERR 2 n=1..10000\r\n", 18);
        return CMD_ERR_ARGS;
    }

    char hdr[80];
    int hl = snprintf(hdr, sizeof(hdr), "OK frame,us,ax,ay,az,gx,gy,gz,temp\r\n");
    io->write((const uint8_t *)hdr, hl);

    for (uint32_t i = 0; i < n; i++)
    {
        uint64_t ts = dwt_timestamp_us();
        sample_and_print(ts, i);
    }
    return CMD_OK;
}

/* ------------------------------------------------------------------ */
/*  IMU main dispatcher                                               */
/* ------------------------------------------------------------------ */
cmd_err_t cmd_imu(int argc, char **argv, cmd_io_t *io)
{
    if (argc < 2)
    {
        io->write((const uint8_t *)"ERR 2 need: IMU ID|ACC|GYRO|ALL|CAL\r\n", 35);
        return CMD_ERR_ARGS;
    }

    if (strcmp(argv[1], "ID") == 0)
        return cmd_imu_id(argc - 1, argv + 1, io);
    else if (strcmp(argv[1], "ACC") == 0)
        return cmd_imu_acc(argc - 1, argv + 1, io);
    else if (strcmp(argv[1], "GYRO") == 0)
        return cmd_imu_gyro(argc - 1, argv + 1, io);
    else if (strcmp(argv[1], "ALL") == 0)
        return cmd_imu_all(argc - 1, argv + 1, io);

    io->write((const uint8_t *)"ERR 2 unknown IMU cmd\r\n", 23);
    return CMD_ERR_ARGS;
}

/* ------------------------------------------------------------------ */
/*  BMP280 commands                                                   */
/* ------------------------------------------------------------------ */
cmd_err_t cmd_bmp(int argc, char **argv, cmd_io_t *io)
{
    if (!bmp_enabled)
    {
        io->write((const uint8_t *)"ERR 3 BMP not found\r\n", 21);
        return CMD_ERR_INTERNAL;
    }

    if (argc > 1 && strcmp(argv[1], "CAL") == 0)
    {
        bmp280_hal_set_ref(&bmp_ctx);
        char buf[48];
        int n = snprintf(buf, sizeof(buf), "OK ref_pres=%.2f ref_alt=%.2f\r\n",
                         bmp_ctx.ref_pressure_hpa, bmp_ctx.ref_altitude_m);
        io->write((const uint8_t *)buf, n);
        return CMD_OK;
    }

    float p, t;
    if (bmp280_hal_read(&bmp_ctx, &p, &t) != 0)
    {
        io->write((const uint8_t *)"ERR 3 read failed\r\n", 19);
        return CMD_ERR_INTERNAL;
    }
    float alt = altitude_abs(p) - bmp_ctx.ref_altitude_m;

    char buf[80];
    int n = snprintf(buf, sizeof(buf), "OK pres=%.2f temp=%.1f alt_rel=%.2f ref_pres=%.2f\r\n",
                     p, t, alt, bmp_ctx.ref_pressure_hpa);
    io->write((const uint8_t *)buf, n);
    return CMD_OK;
}

/* ------------------------------------------------------------------ */
/*  STREAM / STOP                                                     */
/* ------------------------------------------------------------------ */
cmd_err_t cmd_stream(int argc, char **argv, cmd_io_t *io)
{
    if (!bmi_initialized)
    {
        io->write((const uint8_t *)"ERR 3 BMI not init\r\n", 20);
        return CMD_ERR_INTERNAL;
    }

    uint32_t hz = 100;
    if (argc > 1)
        hz = (uint32_t)atol(argv[1]);
    if (hz < 1 || hz > 1000)
    {
        io->write((const uint8_t *)"ERR 2 hz=1..1000\r\n", 18);
        return CMD_ERR_ARGS;
    }

    g_stream.active = 1;
    g_stream.hz = hz;
    g_stream.last_us = dwt_timestamp_us();
    g_stream.frame = 0;
    g_stream.bmp_div = 0;

    led_on();

    char buf[48];
    int n = snprintf(buf, sizeof(buf), "OK STREAM %lu\r\n", (unsigned long)hz);
    io->write((const uint8_t *)buf, n);
    return CMD_OK;
}

cmd_err_t cmd_stop(int argc, char **argv, cmd_io_t *io)
{
    g_stream.active = 0;
    led_off();
    io->write((const uint8_t *)"OK\r\n", 4);
    return CMD_OK;
}

/* ------------------------------------------------------------------ */
/*  Background poller — call from main loop                          */
/* ------------------------------------------------------------------ */
void stream_poll(void)
{
    if (!g_stream.active)
        return;

    uint64_t now = dwt_timestamp_us();
    uint64_t interval = 1000000ULL / g_stream.hz;
    
    if ((now - g_stream.last_us) >= interval)
    {
        g_stream.last_us += interval;
        if ((now - g_stream.last_us) > (interval * 2)) {
            g_stream.last_us = now;
        }
        sample_and_print(now, g_stream.frame);
        g_stream.frame++;
    }
}
