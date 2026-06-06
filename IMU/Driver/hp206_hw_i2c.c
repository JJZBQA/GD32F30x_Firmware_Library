#include "hp206_hw_i2c.h"

static mutex_t i2c_mtx;

static void gpio_port_init(void)
{
    rcu_periph_clock_enable(RCU_GPIOB);
    gpio_init(HP206_I2C_PORT, GPIO_MODE_AF_OD, GPIO_OSPEED_50MHZ,
              HP206_I2C_SCL_PIN | HP206_I2C_SDA_PIN);
}

static void periph_config(void)
{
    rcu_periph_clock_enable(RCU_I2C1);
    i2c_deinit(HP206_I2C_PERIPH);
    i2c_clock_config(HP206_I2C_PERIPH, HP206_I2C_SPEED, I2C_DTCY_2);
    i2c_mode_addr_config(HP206_I2C_PERIPH, I2C_I2CMODE_ENABLE,
                         I2C_ADDFORMAT_7BITS, HP206_I2C_OWN_ADDR);
    i2c_enable(HP206_I2C_PERIPH);
    i2c_ack_config(HP206_I2C_PERIPH, I2C_ACK_ENABLE);
}

void hp206_i2c_init(void)
{
    chMtxObjectInit(&i2c_mtx);
    gpio_port_init();
    periph_config();
}

void hp206_i2c_reset(void)
{
    i2c_deinit(HP206_I2C_PERIPH);

    gpio_init(HP206_I2C_PORT, GPIO_MODE_OUT_PP, GPIO_OSPEED_50MHZ,
              HP206_I2C_SCL_PIN | HP206_I2C_SDA_PIN);
    GPIO_BOP(HP206_I2C_PORT) = HP206_I2C_SCL_PIN | HP206_I2C_SDA_PIN;

    for (int i = 0; i < 9; i++) {
        GPIO_BC(HP206_I2C_PORT) = HP206_I2C_SCL_PIN;
        __NOP(); __NOP(); __NOP(); __NOP(); __NOP();
        GPIO_BOP(HP206_I2C_PORT) = HP206_I2C_SCL_PIN;
        __NOP(); __NOP(); __NOP(); __NOP(); __NOP();
    }
    GPIO_BC(HP206_I2C_PORT) = HP206_I2C_SDA_PIN;
    __NOP(); __NOP(); __NOP(); __NOP(); __NOP();
    GPIO_BOP(HP206_I2C_PORT) = HP206_I2C_SDA_PIN;

    gpio_init(HP206_I2C_PORT, GPIO_MODE_AF_OD, GPIO_OSPEED_50MHZ,
              HP206_I2C_SCL_PIN | HP206_I2C_SDA_PIN);
    periph_config();
}

static uint8_t wait_flag(i2c_flag_enum flag)
{
    uint32_t timeout = HP206_I2C_TIMEOUT;
    while (!i2c_flag_get(HP206_I2C_PERIPH, flag) && timeout--) { }
    return (timeout > 0) ? 1 : 0;
}

static uint8_t wait_flag_clear(i2c_flag_enum flag)
{
    uint32_t timeout = HP206_I2C_TIMEOUT;
    while (i2c_flag_get(HP206_I2C_PERIPH, flag) && timeout--) { }
    return (timeout > 0) ? 1 : 0;
}

static uint8_t wait_stop(void)
{
    uint32_t timeout = HP206_I2C_TIMEOUT;
    while (I2C_CTL0(HP206_I2C_PERIPH) & 0x0200 && timeout--) { }
    return (timeout > 0) ? 1 : 0;
}

uint8_t hp206_i2c_write_cmd(uint8_t dev_addr_7bit, uint8_t cmd)
{
    uint32_t addr_8bit = (uint32_t)(dev_addr_7bit << 1);
    uint8_t ret = 0;

    chMtxLock(&i2c_mtx);

    if (!wait_flag_clear(I2C_FLAG_I2CBSY)) { hp206_i2c_reset(); goto done; }

    i2c_start_on_bus(HP206_I2C_PERIPH);
    if (!wait_flag(I2C_FLAG_SBSEND)) { hp206_i2c_reset(); goto done; }

    i2c_master_addressing(HP206_I2C_PERIPH, addr_8bit, I2C_TRANSMITTER);
    if (!wait_flag(I2C_FLAG_ADDSEND)) { hp206_i2c_reset(); goto done; }
    i2c_flag_clear(HP206_I2C_PERIPH, I2C_FLAG_ADDSEND);

    if (!wait_flag(I2C_FLAG_TBE)) { hp206_i2c_reset(); goto done; }
    i2c_data_transmit(HP206_I2C_PERIPH, cmd);
    if (!wait_flag(I2C_FLAG_BTC)) { hp206_i2c_reset(); goto done; }

    i2c_stop_on_bus(HP206_I2C_PERIPH);
    wait_stop();

    ret = 1;

done:
    chMtxUnlock(&i2c_mtx);
    return ret;
}

uint8_t hp206_i2c_read(uint8_t dev_addr_7bit, uint8_t *data, uint8_t len)
{
    uint32_t addr_8bit = (uint32_t)(dev_addr_7bit << 1);
    uint8_t ret = 0;

    if (len == 0) return 0;

    chMtxLock(&i2c_mtx);

    if (!wait_flag_clear(I2C_FLAG_I2CBSY)) { hp206_i2c_reset(); goto done; }

    i2c_start_on_bus(HP206_I2C_PERIPH);
    if (!wait_flag(I2C_FLAG_SBSEND)) { hp206_i2c_reset(); goto done; }

    i2c_master_addressing(HP206_I2C_PERIPH, addr_8bit, I2C_RECEIVER);
    if (!wait_flag(I2C_FLAG_ADDSEND)) { hp206_i2c_reset(); goto done; }

    if (len == 1) {
        i2c_ack_config(HP206_I2C_PERIPH, I2C_ACK_DISABLE);
        i2c_flag_clear(HP206_I2C_PERIPH, I2C_FLAG_ADDSEND);
        i2c_stop_on_bus(HP206_I2C_PERIPH);
        if (!wait_flag(I2C_FLAG_RBNE)) { hp206_i2c_reset(); goto done; }
        data[0] = i2c_data_receive(HP206_I2C_PERIPH);
        wait_stop();
        i2c_ack_config(HP206_I2C_PERIPH, I2C_ACK_ENABLE);
    } else {
        i2c_flag_clear(HP206_I2C_PERIPH, I2C_FLAG_ADDSEND);
        for (uint8_t i = 0; i < len; i++) {
            if (!wait_flag(I2C_FLAG_RBNE)) { hp206_i2c_reset(); goto done; }
            if (i == (uint8_t)(len - 3)) {
                while (!i2c_flag_get(HP206_I2C_PERIPH, I2C_FLAG_BTC));
                i2c_ack_config(HP206_I2C_PERIPH, I2C_ACK_DISABLE);
            }
            data[i] = i2c_data_receive(HP206_I2C_PERIPH);
        }
        i2c_stop_on_bus(HP206_I2C_PERIPH);
        wait_stop();
        i2c_ack_config(HP206_I2C_PERIPH, I2C_ACK_ENABLE);
    }

    ret = 1;

done:
    chMtxUnlock(&i2c_mtx);
    return ret;
}
