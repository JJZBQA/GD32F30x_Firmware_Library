#include "hw_i2c1.h"

static void hw_i2c1_gpio_init(void)
{
    rcu_periph_clock_enable(RCU_GPIOB);
    gpio_init(HW_I2C1_PORT, GPIO_MODE_AF_OD, GPIO_OSPEED_50MHZ,
              HW_I2C1_SCL_PIN | HW_I2C1_SDA_PIN);
}

static void hw_i2c1_config(void)
{
    rcu_periph_clock_enable(RCU_I2C1);
    i2c_deinit(HW_I2C1_PERIPH);
    i2c_clock_config(HW_I2C1_PERIPH, HW_I2C1_SPEED, I2C_DTCY_2);
    i2c_mode_addr_config(HW_I2C1_PERIPH, I2C_I2CMODE_ENABLE,
                         I2C_ADDFORMAT_7BITS, HW_I2C1_OWN_ADDR);
    i2c_enable(HW_I2C1_PERIPH);
    i2c_ack_config(HW_I2C1_PERIPH, I2C_ACK_ENABLE);
}

void hw_i2c1_init(void)
{
    hw_i2c1_gpio_init();
    hw_i2c1_config();
}

void hw_i2c1_reset(void)
{
    i2c_deinit(HW_I2C1_PERIPH);

    gpio_init(HW_I2C1_PORT, GPIO_MODE_OUT_PP, GPIO_OSPEED_50MHZ,
              HW_I2C1_SCL_PIN | HW_I2C1_SDA_PIN);
    GPIO_BOP(HW_I2C1_PORT) = HW_I2C1_SCL_PIN | HW_I2C1_SDA_PIN;

    for (int i = 0; i < 9; i++) {
        GPIO_BC(HW_I2C1_PORT) = HW_I2C1_SCL_PIN;
        __NOP(); __NOP(); __NOP(); __NOP(); __NOP();
        GPIO_BOP(HW_I2C1_PORT) = HW_I2C1_SCL_PIN;
        __NOP(); __NOP(); __NOP(); __NOP(); __NOP();
    }
    GPIO_BC(HW_I2C1_PORT) = HW_I2C1_SDA_PIN;
    __NOP(); __NOP(); __NOP(); __NOP(); __NOP();
    GPIO_BOP(HW_I2C1_PORT) = HW_I2C1_SDA_PIN;

    gpio_init(HW_I2C1_PORT, GPIO_MODE_AF_OD, GPIO_OSPEED_50MHZ,
              HW_I2C1_SCL_PIN | HW_I2C1_SDA_PIN);
    hw_i2c1_config();
}

static uint8_t wait1_flag(uint32_t i2c_periph, i2c_flag_enum flag)
{
    uint32_t timeout = HW_I2C1_TIMEOUT;
    while (!i2c_flag_get(i2c_periph, flag) && timeout--) { }
    return (timeout > 0) ? 1 : 0;
}

static uint8_t wait1_flag_clear(uint32_t i2c_periph, i2c_flag_enum flag)
{
    uint32_t timeout = HW_I2C1_TIMEOUT;
    while (i2c_flag_get(i2c_periph, flag) && timeout--) { }
    return (timeout > 0) ? 1 : 0;
}

static uint8_t wait1_stop(uint32_t i2c_periph)
{
    uint32_t timeout = HW_I2C1_TIMEOUT;
    while (I2C_CTL0(i2c_periph) & 0x0200 && timeout--) { }
    return (timeout > 0) ? 1 : 0;
}

uint8_t hw_i2c1_write_cmd(uint8_t dev_addr_7bit, uint8_t cmd)
{
    uint32_t addr_8bit = (uint32_t)(dev_addr_7bit << 1);

    if (!wait1_flag_clear(HW_I2C1_PERIPH, I2C_FLAG_I2CBSY)) {
        hw_i2c1_reset();
        return 0;
    }

    i2c_start_on_bus(HW_I2C1_PERIPH);
    if (!wait1_flag(HW_I2C1_PERIPH, I2C_FLAG_SBSEND)) {
        hw_i2c1_reset();
        return 0;
    }

    i2c_master_addressing(HW_I2C1_PERIPH, addr_8bit, I2C_TRANSMITTER);
    if (!wait1_flag(HW_I2C1_PERIPH, I2C_FLAG_ADDSEND)) {
        hw_i2c1_reset();
        return 0;
    }
    i2c_flag_clear(HW_I2C1_PERIPH, I2C_FLAG_ADDSEND);

    if (!wait1_flag(HW_I2C1_PERIPH, I2C_FLAG_TBE)) {
        hw_i2c1_reset();
        return 0;
    }
    i2c_data_transmit(HW_I2C1_PERIPH, cmd);
    if (!wait1_flag(HW_I2C1_PERIPH, I2C_FLAG_BTC)) {
        hw_i2c1_reset();
        return 0;
    }

    i2c_stop_on_bus(HW_I2C1_PERIPH);
    wait1_stop(HW_I2C1_PERIPH);
    return 1;
}

uint8_t hw_i2c1_read(uint8_t dev_addr_7bit, uint8_t *data, uint8_t len)
{
    uint32_t addr_8bit = (uint32_t)(dev_addr_7bit << 1);

    if (!wait1_flag_clear(HW_I2C1_PERIPH, I2C_FLAG_I2CBSY)) {
        hw_i2c1_reset();
        return 0;
    }

    i2c_start_on_bus(HW_I2C1_PERIPH);
    if (!wait1_flag(HW_I2C1_PERIPH, I2C_FLAG_SBSEND)) {
        hw_i2c1_reset();
        return 0;
    }

    i2c_master_addressing(HW_I2C1_PERIPH, addr_8bit, I2C_RECEIVER);
    if (!wait1_flag(HW_I2C1_PERIPH, I2C_FLAG_ADDSEND)) {
        hw_i2c1_reset();
        return 0;
    }

    if (len == 1) {
        i2c_ack_config(HW_I2C1_PERIPH, I2C_ACK_DISABLE);
        i2c_flag_clear(HW_I2C1_PERIPH, I2C_FLAG_ADDSEND);
        i2c_stop_on_bus(HW_I2C1_PERIPH);
        if (!wait1_flag(HW_I2C1_PERIPH, I2C_FLAG_RBNE)) { hw_i2c1_reset(); return 0; }
        data[0] = i2c_data_receive(HW_I2C1_PERIPH);
        wait1_stop(HW_I2C1_PERIPH);
        i2c_ack_config(HW_I2C1_PERIPH, I2C_ACK_ENABLE);
    } else {
        i2c_flag_clear(HW_I2C1_PERIPH, I2C_FLAG_ADDSEND);
        for (uint8_t i = 0; i < len; i++) {
            if (!wait1_flag(HW_I2C1_PERIPH, I2C_FLAG_RBNE)) { hw_i2c1_reset(); return 0; }
            if (i == (uint8_t)(len - 3)) {
                while (!i2c_flag_get(HW_I2C1_PERIPH, I2C_FLAG_BTC));
                i2c_ack_config(HW_I2C1_PERIPH, I2C_ACK_DISABLE);
            }
            data[i] = i2c_data_receive(HW_I2C1_PERIPH);
        }
        i2c_stop_on_bus(HW_I2C1_PERIPH);
        wait1_stop(HW_I2C1_PERIPH);
        i2c_ack_config(HW_I2C1_PERIPH, I2C_ACK_ENABLE);
    }

    return 1;
}