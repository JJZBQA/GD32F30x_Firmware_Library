#pragma once
#include "gd32f30x.h"
#include "ch.h"

#define HP206_I2C_TIMEOUT    50000U
#define HP206_I2C_SPEED      100000U
#define HP206_I2C_OWN_ADDR   0x00U
#define HP206_I2C_PORT       GPIOB
#define HP206_I2C_SCL_PIN    GPIO_PIN_10
#define HP206_I2C_SDA_PIN    GPIO_PIN_11
#define HP206_I2C_PERIPH     I2C1

void    hp206_i2c_init(void);
void    hp206_i2c_reset(void);
uint8_t hp206_i2c_write_cmd(uint8_t dev_addr_7bit, uint8_t cmd);
uint8_t hp206_i2c_read(uint8_t dev_addr_7bit, uint8_t *data, uint8_t len);
