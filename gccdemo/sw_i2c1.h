#pragma once
#include "gd32f30x.h"

#define SW_I2C1_PORT       GPIOB
#define SW_I2C1_SCL_PIN    GPIO_PIN_10
#define SW_I2C1_SDA_PIN    GPIO_PIN_11

void    sw_i2c1_init(void);
uint8_t sw_i2c1_write_cmd(uint8_t dev_addr_7bit, uint8_t cmd);
uint8_t sw_i2c1_read(uint8_t dev_addr_7bit, uint8_t *data, uint8_t len);
void    sw_i2c1_reset(void);
