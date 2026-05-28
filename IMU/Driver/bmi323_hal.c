#include "bmi323_hal.h"
#include "spi0.h"
#include "core_debug.h"
#include <stdio.h>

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
            spi0_init();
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
