#include "bmi323_hal.h"
#include "bmi323.h"
#include "spi0.h"
#include "core_debug.h"
#include <stdio.h>
#include <math.h>

#define READ_WRITE_LEN  UINT8_C(8)

static uint8_t dev_addr;

static BMI3_INTF_RET_TYPE bmi3_spi_read(uint8_t reg_addr, uint8_t *reg_data, uint32_t len, void *intf_ptr)
{
    (void)intf_ptr;
    spi0_cs_low();
    spi0_tx_rx_byte(reg_addr);
    for (uint32_t i = 0; i < len; i++)
    {
        reg_data[i] = spi0_tx_rx_byte(0x00);
    }
    spi0_cs_high();
    return BMI3_INTF_RET_SUCCESS;
}

static BMI3_INTF_RET_TYPE bmi3_spi_write(uint8_t reg_addr, const uint8_t *reg_data, uint32_t len, void *intf_ptr)
{
    (void)intf_ptr;
    spi0_cs_low();
    spi0_tx_rx_byte(reg_addr);
    for (uint32_t i = 0; i < len; i++)
    {
        spi0_tx_rx_byte(reg_data[i]);
    }
    spi0_cs_high();
    return BMI3_INTF_RET_SUCCESS;
}

static void bmi3_delay_us(uint32_t period, void *intf_ptr)
{
    (void)intf_ptr;
    uint32_t start = DWT->CYCCNT;
    uint32_t ticks = (SystemCoreClock / 1000000U) * period;
    while ((DWT->CYCCNT - start) < ticks);
}

int8_t bmi3_interface_init(struct bmi3_dev *dev, int8_t intf)
{
    int8_t rslt = BMI3_OK;

    if (dev != NULL)
    {
        if (intf == BMI3_SPI_INTF)
        {
            // spi0_init();
            dev_addr = 0;
            dev->read = bmi3_spi_read;
            dev->write = bmi3_spi_write;
            dev->intf = BMI3_SPI_INTF;
        }

        dev->delay_us = bmi3_delay_us;
        dev->intf_ptr = &dev_addr;
        dev->read_write_len = READ_WRITE_LEN;
    }
    else
    {
        rslt = BMI3_E_NULL_PTR;
    }

    return rslt;
}

void bmi3_error_codes_print_result(const char api_name[], int8_t rslt)
{
    switch (rslt)
    {
        case BMI3_OK:
            break;
        case BMI3_E_NULL_PTR:
            printf("%s Error: Null pointer\r\n", api_name);
            break;
        case BMI3_E_COM_FAIL:
            printf("%s Error: Communication failure\r\n", api_name);
            break;
        case BMI3_E_DEV_NOT_FOUND:
            printf("%s Error: Device not found (chip ID mismatch)\r\n", api_name);
            break;
        case BMI3_E_INVALID_SENSOR:
            printf("%s Error: Invalid sensor\r\n", api_name);
            break;
        case BMI3_E_INVALID_INT_PIN:
            printf("%s Error: Invalid interrupt pin\r\n", api_name);
            break;
        case BMI3_E_ACC_INVALID_CFG:
            printf("%s Error: Invalid accel config\r\n", api_name);
            break;
        case BMI3_E_GYRO_INVALID_CFG:
            printf("%s Error: Invalid gyro config\r\n", api_name);
            break;
        case BMI3_E_INVALID_INPUT:
            printf("%s Error: Invalid input\r\n", api_name);
            break;
        case BMI3_E_INVALID_STATUS:
            printf("%s Error: Invalid status\r\n", api_name);
            break;
        case BMI3_E_DATA_RDY_INT_FAILED:
            printf("%s Error: Data ready interrupt failed\r\n", api_name);
            break;
        default:
            printf("%s Error: Unknown error code %d\r\n", api_name, rslt);
            break;
    }
}

void bmi3_coines_deinit(void)
{
}

int8_t bmi3_read_all(struct bmi3_dev *dev, bmi3_raw_data_t *out)
{
    uint8_t buf[BMI3_BURST_LEN + 2];
    uint8_t dummy = dev->dummy_byte;
    uint8_t reg_addr = BMI3_REG_ACC_DATA_X | BMI3_SPI_RD_MASK;
    int8_t rslt = dev->read(reg_addr, buf, BMI3_BURST_LEN + dummy, dev->intf_ptr);
    if (rslt != BMI3_INTF_RET_SUCCESS) {
        return rslt;
    }
    out->acc_x = (int16_t)(buf[0 + dummy] | (uint16_t)buf[1 + dummy] << 8);
    out->acc_y = (int16_t)(buf[2 + dummy] | (uint16_t)buf[3 + dummy] << 8);
    out->acc_z = (int16_t)(buf[4 + dummy] | (uint16_t)buf[5 + dummy] << 8);
    out->gyr_x = (int16_t)(buf[6 + dummy] | (uint16_t)buf[7 + dummy] << 8);
    out->gyr_y = (int16_t)(buf[8 + dummy] | (uint16_t)buf[9 + dummy] << 8);
    out->gyr_z = (int16_t)(buf[10 + dummy] | (uint16_t)buf[11 + dummy] << 8);
    out->temp  = (int16_t)(buf[12 + dummy] | (uint16_t)buf[13 + dummy] << 8);
    return BMI3_OK;
}

int8_t bmi323_set_accel_gyro_config(struct bmi3_dev *dev,
    uint8_t acc_odr, uint8_t gyr_odr)
{
    int8_t rslt;
    struct bmi3_sens_config config[2] = {{0}};
    config[0].type = BMI323_ACCEL;
    config[1].type = BMI323_GYRO;

    rslt = bmi323_get_sensor_config(config, 2, dev);
    if (rslt != BMI323_OK) return rslt;

    config[0].cfg.acc.odr = acc_odr;
    config[0].cfg.acc.range = BMI3_ACC_RANGE_2G;
    config[0].cfg.acc.bwp = BMI3_ACC_BW_ODR_QUARTER;
    config[0].cfg.acc.avg_num = BMI3_ACC_AVG1;
    config[0].cfg.acc.acc_mode = BMI3_ACC_MODE_NORMAL;

    config[1].cfg.gyr.odr = gyr_odr;
    config[1].cfg.gyr.range = BMI3_GYR_RANGE_2000DPS;
    config[1].cfg.gyr.bwp = BMI3_GYR_BW_ODR_HALF;
    config[1].cfg.gyr.gyr_mode = BMI3_GYR_MODE_NORMAL;
    config[1].cfg.gyr.avg_num = BMI3_GYR_AVG1;

    return bmi323_set_sensor_config(config, 2, dev);
}

int8_t bmi323_set_accel_gyro_config_ranged(struct bmi3_dev *dev,
    uint8_t acc_odr, uint8_t gyr_odr, uint8_t acc_range, uint8_t gyr_range)
{
    int8_t rslt;
    struct bmi3_sens_config config[2] = {{0}};
    config[0].type = BMI323_ACCEL;
    config[1].type = BMI323_GYRO;

    rslt = bmi323_get_sensor_config(config, 2, dev);
    if (rslt != BMI323_OK) return rslt;

    config[0].cfg.acc.odr = acc_odr;
    config[0].cfg.acc.range = acc_range;
    config[0].cfg.acc.bwp = BMI3_ACC_BW_ODR_QUARTER;
    config[0].cfg.acc.avg_num = BMI3_ACC_AVG1;
    config[0].cfg.acc.acc_mode = BMI3_ACC_MODE_NORMAL;

    config[1].cfg.gyr.odr = gyr_odr;
    config[1].cfg.gyr.range = gyr_range;
    config[1].cfg.gyr.bwp = BMI3_GYR_BW_ODR_HALF;
    config[1].cfg.gyr.gyr_mode = BMI3_GYR_MODE_NORMAL;
    config[1].cfg.gyr.avg_num = BMI3_GYR_AVG1;

    return bmi323_set_sensor_config(config, 2, dev);
}

float bmi323_lsb_to_g(int16_t val, float g_range, uint8_t bit_width)
{
    return (val * g_range) / (float)(1UL << (bit_width - 1));
}

float bmi323_lsb_to_dps(int16_t val, float dps_range, uint8_t bit_width)
{
    return (dps_range / (float)(1UL << (bit_width - 1))) * val;
}

float bmi323_lsb_to_radps(int16_t val, float dps_range, uint8_t bit_width)
{
    return bmi323_lsb_to_dps(val, dps_range, bit_width) * 3.1415926535f / 180.0f;
}
