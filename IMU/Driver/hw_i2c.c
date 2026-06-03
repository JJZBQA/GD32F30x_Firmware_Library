#include "hw_i2c.h"

mutex_t i2c_mtx;

void hw_i2c_gpio_init(void)
{
    rcu_periph_clock_enable(BOARD_I2C0_CLK);
    gpio_init(HW_I2C_PORT, GPIO_MODE_AF_OD, GPIO_OSPEED_50MHZ,
              HW_I2C_SCL_PIN | HW_I2C_SDA_PIN);
}

void hw_i2c_config(void)
{
    rcu_periph_clock_enable(RCU_I2C0);
    i2c_deinit(HW_I2C_PERIPH);
    i2c_clock_config(HW_I2C_PERIPH, HW_I2C_SPEED, I2C_DTCY_2);
    i2c_mode_addr_config(HW_I2C_PERIPH, I2C_I2CMODE_ENABLE,
                         I2C_ADDFORMAT_7BITS, HW_I2C_OWN_ADDR);
    i2c_enable(HW_I2C_PERIPH);
    i2c_ack_config(HW_I2C_PERIPH, I2C_ACK_ENABLE);
}

void hw_i2c_init(void)
{
    chMtxObjectInit(&i2c_mtx);
    hw_i2c_gpio_init();
    hw_i2c_config();
}

void hw_i2c_bus_reset(void)
{
    i2c_deinit(HW_I2C_PERIPH);

    gpio_init(HW_I2C_PORT, GPIO_MODE_OUT_PP, GPIO_OSPEED_50MHZ,
              HW_I2C_SCL_PIN | HW_I2C_SDA_PIN);
    GPIO_BOP(HW_I2C_PORT) = HW_I2C_SCL_PIN | HW_I2C_SDA_PIN;

    for (int i = 0; i < 9; i++) {
        GPIO_BC(HW_I2C_PORT) = HW_I2C_SCL_PIN;
        __NOP(); __NOP(); __NOP(); __NOP(); __NOP();
        GPIO_BOP(HW_I2C_PORT) = HW_I2C_SCL_PIN;
        __NOP(); __NOP(); __NOP(); __NOP(); __NOP();
    }
    GPIO_BC(HW_I2C_PORT) = HW_I2C_SDA_PIN;
    __NOP(); __NOP(); __NOP(); __NOP(); __NOP();
    GPIO_BOP(HW_I2C_PORT) = HW_I2C_SDA_PIN;

    gpio_init(HW_I2C_PORT, GPIO_MODE_AF_OD, GPIO_OSPEED_50MHZ,
              HW_I2C_SCL_PIN | HW_I2C_SDA_PIN);
    hw_i2c_config();
}

static uint8_t wait_flag(uint32_t i2c_periph, i2c_flag_enum flag)
{
    uint32_t timeout = HW_I2C_TIMEOUT;
    while (!i2c_flag_get(i2c_periph, flag) && timeout--) { }
    return (timeout > 0) ? 1 : 0;
}

static uint8_t wait_flag_clear(uint32_t i2c_periph, i2c_flag_enum flag)
{
    uint32_t timeout = HW_I2C_TIMEOUT;
    while (i2c_flag_get(i2c_periph, flag) && timeout--) { }
    return (timeout > 0) ? 1 : 0;
}

static uint8_t wait_stop(uint32_t i2c_periph)
{
    uint32_t timeout = HW_I2C_TIMEOUT;
    while (I2C_CTL0(i2c_periph) & 0x0200 && timeout--) { }
    return (timeout > 0) ? 1 : 0;
}

uint8_t hw_i2c_probe(uint8_t addr_7bit)
{
    uint8_t ret = 0;
    uint32_t addr_8bit = (uint32_t)(addr_7bit << 1);
    uint32_t timeout;

    chMtxLock(&i2c_mtx);

    if (!wait_flag_clear(HW_I2C_PERIPH, I2C_FLAG_I2CBSY)) {
        hw_i2c_bus_reset();
        goto done;
    }

    i2c_start_on_bus(HW_I2C_PERIPH);
    if (!wait_flag(HW_I2C_PERIPH, I2C_FLAG_SBSEND)) {
        hw_i2c_bus_reset();
        goto done;
    }

    i2c_master_addressing(HW_I2C_PERIPH, addr_8bit, I2C_TRANSMITTER);

    timeout = HW_I2C_TIMEOUT;
    while (timeout--) {
        if (i2c_flag_get(HW_I2C_PERIPH, I2C_FLAG_ADDSEND)) {
            i2c_flag_clear(HW_I2C_PERIPH, I2C_FLAG_ADDSEND);
            i2c_stop_on_bus(HW_I2C_PERIPH);
            wait_stop(HW_I2C_PERIPH);
            ret = 1;
            goto done;
        }
        if (i2c_flag_get(HW_I2C_PERIPH, I2C_FLAG_AERR)) {
            i2c_flag_clear(HW_I2C_PERIPH, I2C_FLAG_AERR);
            i2c_stop_on_bus(HW_I2C_PERIPH);
            wait_stop(HW_I2C_PERIPH);
            goto done;
        }
    }

    hw_i2c_bus_reset();

done:
    chMtxUnlock(&i2c_mtx);
    return ret;
}

int8_t hw_i2c_bus_write(uint8_t dev_addr, uint8_t reg_addr, uint8_t *data, uint8_t len)
{
    int8_t ret = 0;
    uint32_t addr_8bit = (uint32_t)(dev_addr << 1);

    chMtxLock(&i2c_mtx);

    if (!wait_flag_clear(HW_I2C_PERIPH, I2C_FLAG_I2CBSY)) { hw_i2c_bus_reset(); ret = -1; goto done; }

    i2c_start_on_bus(HW_I2C_PERIPH);
    if (!wait_flag(HW_I2C_PERIPH, I2C_FLAG_SBSEND)) { hw_i2c_bus_reset(); ret = -1; goto done; }

    i2c_master_addressing(HW_I2C_PERIPH, addr_8bit, I2C_TRANSMITTER);
    if (!wait_flag(HW_I2C_PERIPH, I2C_FLAG_ADDSEND)) { hw_i2c_bus_reset(); ret = -1; goto done; }
    i2c_flag_clear(HW_I2C_PERIPH, I2C_FLAG_ADDSEND);

    if (!wait_flag(HW_I2C_PERIPH, I2C_FLAG_TBE)) { hw_i2c_bus_reset(); ret = -1; goto done; }
    i2c_data_transmit(HW_I2C_PERIPH, reg_addr);
    if (!wait_flag(HW_I2C_PERIPH, I2C_FLAG_BTC)) { hw_i2c_bus_reset(); ret = -1; goto done; }

    for (uint8_t i = 0; i < len; i++) {
        i2c_data_transmit(HW_I2C_PERIPH, data[i]);
        if (!wait_flag(HW_I2C_PERIPH, I2C_FLAG_BTC)) { hw_i2c_bus_reset(); ret = -1; goto done; }
    }

    i2c_stop_on_bus(HW_I2C_PERIPH);
    wait_stop(HW_I2C_PERIPH);

done:
    chMtxUnlock(&i2c_mtx);
    return ret;
}

int8_t hw_i2c_bus_read(uint8_t dev_addr, uint8_t reg_addr, uint8_t *data, uint8_t len)
{
    int8_t ret = 0;
    uint32_t addr_8bit = (uint32_t)(dev_addr << 1);

    chMtxLock(&i2c_mtx);

    if (!wait_flag_clear(HW_I2C_PERIPH, I2C_FLAG_I2CBSY)) { hw_i2c_bus_reset(); ret = -1; goto done; }

    i2c_start_on_bus(HW_I2C_PERIPH);
    if (!wait_flag(HW_I2C_PERIPH, I2C_FLAG_SBSEND)) { hw_i2c_bus_reset(); ret = -1; goto done; }

    i2c_master_addressing(HW_I2C_PERIPH, addr_8bit, I2C_TRANSMITTER);
    if (!wait_flag(HW_I2C_PERIPH, I2C_FLAG_ADDSEND)) { hw_i2c_bus_reset(); ret = -1; goto done; }
    i2c_flag_clear(HW_I2C_PERIPH, I2C_FLAG_ADDSEND);

    if (!wait_flag(HW_I2C_PERIPH, I2C_FLAG_TBE)) { hw_i2c_bus_reset(); ret = -1; goto done; }
    i2c_data_transmit(HW_I2C_PERIPH, reg_addr);
    if (!wait_flag(HW_I2C_PERIPH, I2C_FLAG_BTC)) { hw_i2c_bus_reset(); ret = -1; goto done; }

    i2c_start_on_bus(HW_I2C_PERIPH);
    if (!wait_flag(HW_I2C_PERIPH, I2C_FLAG_SBSEND)) { hw_i2c_bus_reset(); ret = -1; goto done; }

    i2c_master_addressing(HW_I2C_PERIPH, addr_8bit, I2C_RECEIVER);
    if (!wait_flag(HW_I2C_PERIPH, I2C_FLAG_ADDSEND)) { hw_i2c_bus_reset(); ret = -1; goto done; }

    if (len == 1) {
        i2c_ack_config(HW_I2C_PERIPH, I2C_ACK_DISABLE);
        i2c_flag_clear(HW_I2C_PERIPH, I2C_FLAG_ADDSEND);
        i2c_stop_on_bus(HW_I2C_PERIPH);
        if (!wait_flag(HW_I2C_PERIPH, I2C_FLAG_RBNE)) { hw_i2c_bus_reset(); ret = -1; goto done; }
        data[0] = i2c_data_receive(HW_I2C_PERIPH);
        wait_stop(HW_I2C_PERIPH);
        i2c_ack_config(HW_I2C_PERIPH, I2C_ACK_ENABLE);
    } else if (len == 2) {
        i2c_ackpos_config(HW_I2C_PERIPH, I2C_ACKPOS_NEXT);
        i2c_ack_config(HW_I2C_PERIPH, I2C_ACK_DISABLE);
        i2c_flag_clear(HW_I2C_PERIPH, I2C_FLAG_ADDSEND);
        if (!wait_flag(HW_I2C_PERIPH, I2C_FLAG_BTC)) { hw_i2c_bus_reset(); ret = -1; goto done; }
        i2c_stop_on_bus(HW_I2C_PERIPH);
        if (!wait_flag(HW_I2C_PERIPH, I2C_FLAG_RBNE)) { hw_i2c_bus_reset(); ret = -1; goto done; }
        data[0] = i2c_data_receive(HW_I2C_PERIPH);
        if (!wait_flag(HW_I2C_PERIPH, I2C_FLAG_RBNE)) { hw_i2c_bus_reset(); ret = -1; goto done; }
        data[1] = i2c_data_receive(HW_I2C_PERIPH);
        wait_stop(HW_I2C_PERIPH);
        i2c_ackpos_config(HW_I2C_PERIPH, I2C_ACKPOS_CURRENT);
        i2c_ack_config(HW_I2C_PERIPH, I2C_ACK_ENABLE);
    } else {
        i2c_flag_clear(HW_I2C_PERIPH, I2C_FLAG_ADDSEND);
        for (uint8_t i = 0; i < len; i++) {
            if (!wait_flag(HW_I2C_PERIPH, I2C_FLAG_RBNE)) { hw_i2c_bus_reset(); ret = -1; goto done; }
            if (i == (uint8_t)(len - 3)) {
                while (!i2c_flag_get(HW_I2C_PERIPH, I2C_FLAG_BTC));
                i2c_ack_config(HW_I2C_PERIPH, I2C_ACK_DISABLE);
            }
            data[i] = i2c_data_receive(HW_I2C_PERIPH);
        }
    i2c_stop_on_bus(HW_I2C_PERIPH);
    wait_stop(HW_I2C_PERIPH);
    i2c_ack_config(HW_I2C_PERIPH, I2C_ACK_ENABLE);
    }

done:
    chMtxUnlock(&i2c_mtx);
    return ret;
}



void hw_i2c_scan(uint8_t *found_list, uint8_t *count)
{
    *count = 0;
    for (uint16_t addr = 1; addr < 0x7F; addr++) {
        if (hw_i2c_probe((uint8_t)addr)) {
            found_list[(*count)++] = (uint8_t)addr;
        }
    }
}