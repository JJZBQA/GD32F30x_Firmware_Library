#include "sw_i2c1.h"

/* PB10 → CTL1 bits 8-11, PB11 → CTL1 bits 12-15 */
#define CTL_PB10_SHIFT  8U
#define CTL_PB11_SHIFT  12U
#define CTL_MSK(s)      (0xFU << (s))
#define CTL_VAL(s, v)   ((v) << (s))

static inline void i2c_delay(void)
{
    volatile uint16_t cnt = 20;
    while (cnt--);
}

static inline void scl_high(void) { GPIO_BOP(SW_I2C1_PORT) = SW_I2C1_SCL_PIN; }
static inline void scl_low(void)  { GPIO_BC(SW_I2C1_PORT)  = SW_I2C1_SCL_PIN; }

static inline void sda_out(void)
{
    uint32_t r = GPIO_CTL1(SW_I2C1_PORT);
    r = (r & ~CTL_MSK(CTL_PB11_SHIFT)) | CTL_VAL(CTL_PB11_SHIFT, 0x3U);
    GPIO_CTL1(SW_I2C1_PORT) = r;
}

static inline void sda_in_pu(void)
{
    uint32_t r = GPIO_CTL1(SW_I2C1_PORT);
    r = (r & ~CTL_MSK(CTL_PB11_SHIFT)) | CTL_VAL(CTL_PB11_SHIFT, 0x8U);
    GPIO_CTL1(SW_I2C1_PORT) = r;
    GPIO_BOP(SW_I2C1_PORT) = SW_I2C1_SDA_PIN;
}

static inline void sda_high(void) { sda_out(); GPIO_BOP(SW_I2C1_PORT) = SW_I2C1_SDA_PIN; }
static inline void sda_low(void)  { sda_out(); GPIO_BC(SW_I2C1_PORT)  = SW_I2C1_SDA_PIN; }
static inline uint8_t sda_read(void) { return (GPIO_ISTAT(SW_I2C1_PORT) & SW_I2C1_SDA_PIN) != 0U; }

static void i2c_start(void)
{
    scl_high(); i2c_delay();
    sda_high(); i2c_delay();
    sda_low();  i2c_delay();
    scl_low();  i2c_delay();
}

static void i2c_stop(void)
{
    sda_low();  i2c_delay();
    scl_high(); i2c_delay();
    sda_high(); i2c_delay();
}

static uint8_t i2c_write_byte(uint8_t data)
{
    uint8_t ack;
    for (uint8_t i = 0; i < 8; i++) {
        scl_low(); i2c_delay();
        if (data & 0x80) sda_high(); else sda_low();
        data <<= 1;
        i2c_delay();
        scl_high(); i2c_delay();
    }
    scl_low(); i2c_delay();
    sda_in_pu(); i2c_delay();
    scl_high(); i2c_delay();
    ack = sda_read() ? 0U : 1U;
    scl_low(); i2c_delay();
    sda_out(); i2c_delay();
    return ack;
}

static uint8_t i2c_read_byte(void)
{
    uint8_t data = 0;
    scl_low(); i2c_delay();
    sda_in_pu(); i2c_delay();
    for (uint8_t i = 0; i < 8; i++) {
        scl_high(); i2c_delay();
        data <<= 1;
        if (sda_read()) data |= 1;
        i2c_delay();
        scl_low(); i2c_delay();
    }
    sda_out(); i2c_delay();
    return data;
}

static void i2c_put_ack(uint8_t ack)
{
    scl_low(); i2c_delay();
    if (ack) sda_low(); else sda_high();
    i2c_delay();
    scl_high(); i2c_delay();
    scl_low(); i2c_delay();
}

/* ---------------------------------------------------------------- */

void sw_i2c1_init(void)
{
    rcu_periph_clock_enable(RCU_GPIOB);

    uint32_t r = GPIO_CTL1(SW_I2C1_PORT);
    r = (r & ~CTL_MSK(CTL_PB10_SHIFT)) | CTL_VAL(CTL_PB10_SHIFT, 0x3U);
    r = (r & ~CTL_MSK(CTL_PB11_SHIFT)) | CTL_VAL(CTL_PB11_SHIFT, 0x3U);
    GPIO_CTL1(SW_I2C1_PORT) = r;

    GPIO_BOP(SW_I2C1_PORT) = SW_I2C1_SCL_PIN | SW_I2C1_SDA_PIN;
}

uint8_t sw_i2c1_write_cmd(uint8_t dev_addr_7bit, uint8_t cmd)
{
    uint8_t addr = (uint8_t)(dev_addr_7bit << 1);
    i2c_start();
    if (!i2c_write_byte(addr)) { i2c_stop(); return 0; }
    if (!i2c_write_byte(cmd))  { i2c_stop(); return 0; }
    i2c_stop();
    return 1;
}

uint8_t sw_i2c1_read(uint8_t dev_addr_7bit, uint8_t *data, uint8_t len)
{
    if (len == 0) return 0;
    uint8_t addr = (uint8_t)(dev_addr_7bit << 1) | 0x01U;
    i2c_start();
    if (!i2c_write_byte(addr)) { i2c_stop(); return 0; }
    for (uint8_t i = 0; i < len; i++) {
        data[i] = i2c_read_byte();
        i2c_put_ack(i < len - 1);
    }
    i2c_stop();
    return 1;
}

void sw_i2c1_reset(void)
{
    sda_out(); i2c_delay();
    scl_low(); i2c_delay();
    for (int i = 0; i < 9; i++) {
        scl_high(); i2c_delay();
        scl_low(); i2c_delay();
    }
    sda_high(); i2c_delay();
    scl_high(); i2c_delay();
}
