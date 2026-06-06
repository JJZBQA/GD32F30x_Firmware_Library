#ifndef _I2C_H_
#define _I2C_H_
#include "stm32l0xx_hal.h"
#include <rtthread.h>
#include <stdbool.h>

#define I2C_SDA_PORT		GPIOB
#define I2C_SDA_PIN			GPIO_PIN_2

#define I2C_SCL_PORT		GPIOB
#define I2C_SCL_PIN			GPIO_PIN_1

#define I2C_SDA_GPIO_CLK_ENABLE()	__HAL_RCC_GPIOB_CLK_ENABLE()
#define I2C_SCL_GPIO_CLK_ENABLE()	__HAL_RCC_GPIOB_CLK_ENABLE()

#define I2C_SDA_HIGH()		HAL_GPIO_WritePin(I2C_SDA_PORT,I2C_SDA_PIN,GPIO_PIN_SET)
#define I2C_SDA_LOW()			HAL_GPIO_WritePin(I2C_SDA_PORT,I2C_SDA_PIN,GPIO_PIN_RESET)

#define I2C_SCL_HIGH()		HAL_GPIO_WritePin(I2C_SCL_PORT,I2C_SCL_PIN,GPIO_PIN_SET)
#define I2C_SCL_LOW()			HAL_GPIO_WritePin(I2C_SCL_PORT,I2C_SCL_PIN,GPIO_PIN_RESET)

#define I2C_SDA_READ()   	HAL_GPIO_ReadPin(I2C_SDA_PORT,I2C_SDA_PIN)


#define I2C_ACK                   0          //Ó¦´ð
#define I2C_NOACK                 1          //·ÇÓ¦´ð



void i2c_io_init(void);
uint8_t i2c_read(uint8_t chip_addr, uint8_t *ptr, uint8_t length);
uint8_t i2c_burst_write(uint8_t chip_addr, uint8_t reg_addr, uint8_t *ptr, uint8_t length);
uint8_t i2c_burst_read(uint8_t chip_addr, uint8_t reg_addr, uint8_t *ptr, uint8_t length);
uint8_t i2c_write_single(uint8_t chip_addr, uint8_t Data);




#endif
