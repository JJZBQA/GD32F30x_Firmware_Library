#include "hp206_i2c.h"

/* adjust based on MCU speed */
void i2c_delay(void)
{
    volatile uint16_t cnt = 40;
    while (cnt--)
        ;
}

void i2c_sda_output(void)
{
    uint32_t r = GPIO_CTL1(I2C_PORT);
    r = (r & ~(0xFU << I2C_SDA_CTL_SHIFT)) | (0x3U << I2C_SDA_CTL_SHIFT);
    GPIO_CTL1(I2C_PORT) = r;
}

void i2c_sda_input(void)
{
    uint32_t r = GPIO_CTL1(I2C_PORT);
    r = (r & ~(0xFU << I2C_SDA_CTL_SHIFT)) | (0x8U << I2C_SDA_CTL_SHIFT);
    GPIO_CTL1(I2C_PORT) = r;
    GPIO_BOP(I2C_PORT) = I2C_SDA_PIN;
    i2c_delay();
}

void i2c_io_init(void)
{
    rcu_periph_clock_enable(BOARD_I2C1_CLK);

    uint32_t r = GPIO_CTL1(I2C_PORT);
    r = (r & ~(0xFU << I2C_SCL_CTL_SHIFT)) | (0x3U << I2C_SCL_CTL_SHIFT);
    r = (r & ~(0xFU << I2C_SDA_CTL_SHIFT)) | (0x3U << I2C_SDA_CTL_SHIFT);
    GPIO_CTL1(I2C_PORT) = r;

    I2C_SDA_HIGH();
    I2C_SCL_HIGH();
}

void i2c_start(void)
{
    I2C_SCL_HIGH();
    i2c_delay();
    I2C_SDA_HIGH();
    i2c_delay();
    I2C_SDA_LOW();
    i2c_delay();
    I2C_SCL_LOW();
    i2c_delay();
}

void i2c_stop(void)
{
    I2C_SDA_LOW();
    i2c_delay();
    I2C_SCL_HIGH();
    i2c_delay();
    I2C_SDA_HIGH();
    i2c_delay();
}

void i2c_put_ack(uint8_t Ack)
{
    I2C_SCL_LOW();
    i2c_delay();
    if (Ack == I2C_ACK)
        I2C_SDA_LOW();
    else
        I2C_SDA_HIGH();
    i2c_delay();
    I2C_SCL_HIGH();
    i2c_delay();
    I2C_SCL_LOW();
    i2c_delay();
}

uint8_t i2c_get_ack(void)
{
    uint8_t ack;
    I2C_SCL_LOW();
    i2c_delay();
    i2c_sda_input();
    I2C_SCL_HIGH();
    i2c_delay();
    if (I2C_SDA_READ())
        ack = I2C_NOACK;
    else
        ack = I2C_ACK;
    I2C_SCL_LOW();
    i2c_delay();
    i2c_sda_output();
    return ack;
}

uint8_t i2c_write_byte(uint8_t Data)
{
    uint8_t cnt;
    for (cnt = 0; cnt < 8; cnt++)
    {
        I2C_SCL_LOW();
        i2c_delay();
        if (Data & 0x80)
            I2C_SDA_HIGH();
        else
            I2C_SDA_LOW();
        Data <<= 1;
        i2c_delay();
        I2C_SCL_HIGH();
        i2c_delay();
    }
    I2C_SCL_LOW();
    i2c_delay();
    return i2c_get_ack();
}

uint8_t i2c_read_byte(void)
{
    uint8_t cnt;
    uint8_t Data = 0;
    I2C_SCL_LOW();
    i2c_delay();
    i2c_sda_input();
    for (cnt = 0; cnt < 8; cnt++)
    {
        I2C_SCL_HIGH();
        i2c_delay();
        Data <<= 1;
        if (I2C_SDA_READ())
            Data |= 0x01;
        else
            Data &= 0xFE;
        i2c_delay();
        I2C_SCL_LOW();
        i2c_delay();
    }
    i2c_sda_output();
    return Data;
}

uint8_t i2c_write(uint8_t chip_addr, uint8_t *ptr, uint8_t length)
{
    uint8_t i;
    i2c_start();
    if (i2c_write_byte(chip_addr) == I2C_ACK)
    {
        for (i = 0; i < length; i++)
        {
            i2c_write_byte(ptr[i]);
        }
        i2c_stop();
        return true;
    }
    i2c_stop();
    return false;
}

uint8_t i2c_read(uint8_t chip_addr, uint8_t *ptr, uint8_t length)
{
    uint8_t i;
    if (length == 0)
        return false;
    length -= 1;
    i2c_start();
    if (i2c_write_byte(chip_addr | 0x01) == I2C_ACK)
    {
        for (i = 0; i < length; i++)
        {
            ptr[i] = i2c_read_byte();
            i2c_put_ack(I2C_ACK);
        }
        ptr[i] = i2c_read_byte();
        i2c_put_ack(I2C_NOACK);
        i2c_stop();
        return true;
    }
    i2c_stop();
    return false;
}

uint8_t i2c_write_single(uint8_t chip_addr, uint8_t Data)
{
    if (i2c_write(chip_addr, &Data, 1))
        return true;
    else
        return false;
}

uint8_t i2c_burst_write(uint8_t chip_addr, uint8_t reg_addr, uint8_t *ptr, uint8_t length)
{
    uint8_t i;
    i2c_start();
    if (i2c_write_byte(chip_addr) == I2C_ACK)
    {
        if (i2c_write_byte(reg_addr) == I2C_ACK)
        {
            for (i = 0; i < length; i++)
            {
                i2c_write_byte(ptr[i]);
            }
            i2c_stop();
            return true;
        }
    }
    i2c_stop();
    return false;
}

uint8_t i2c_burst_read(uint8_t chip_addr, uint8_t reg_addr, uint8_t *ptr, uint8_t length)
{
    if (i2c_write(chip_addr, &reg_addr, 1))
    {
        if (i2c_read(chip_addr, ptr, length))
            return true;
    }
    return false;
}
