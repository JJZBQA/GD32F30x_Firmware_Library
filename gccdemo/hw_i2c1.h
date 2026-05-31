#pragma once
#include "gd32f30x.h"

#define HW_I2C1_TIMEOUT    5000U
#define HW_I2C1_SPEED      400000U
#define HW_I2C1_OWN_ADDR   0x00U
#define HW_I2C1_PORT       GPIOB
#define HW_I2C1_SCL_PIN    GPIO_PIN_10
#define HW_I2C1_SDA_PIN    GPIO_PIN_11
#define HW_I2C1_PERIPH     I2C1

void    hw_i2c1_init(void);
uint8_t hw_i2c1_write_cmd(uint8_t dev_addr_7bit, uint8_t cmd);
uint8_t hw_i2c1_read(uint8_t dev_addr_7bit, uint8_t *data, uint8_t len);
void    hw_i2c1_reset(void);