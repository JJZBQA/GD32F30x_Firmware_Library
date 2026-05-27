#pragma once
#include "gd32f30x.h"

#define HW_I2C_TIMEOUT    50000U
#define HW_I2C_OWN_ADDR   0x00U
#define HW_I2C_SPEED      400000U
#define HW_I2C_PORT       GPIOB
#define HW_I2C_SCL_PIN    GPIO_PIN_6
#define HW_I2C_SDA_PIN    GPIO_PIN_7
#define HW_I2C_PERIPH     I2C0

void    hw_i2c_gpio_init(void);
void    hw_i2c_config(void);
void    hw_i2c_init(void);
uint8_t hw_i2c_probe(uint8_t addr_7bit);
int8_t  hw_i2c_bus_write(uint8_t dev_addr, uint8_t reg_addr, uint8_t *data, uint8_t len);
int8_t  hw_i2c_bus_read(uint8_t dev_addr, uint8_t reg_addr, uint8_t *data, uint8_t len);
void    hw_i2c_scan(uint8_t *found_list, uint8_t *count);
void    hw_i2c_bus_reset(void);
