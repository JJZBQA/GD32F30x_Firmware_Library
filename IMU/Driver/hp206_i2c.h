#ifndef _HP206_I2C_H_
#define _HP206_I2C_H_

#include "gd32f30x.h"
#include <stdbool.h>
#include "board/board.h"

/* PB10 = SCL, PB11 = SDA */
#define I2C_PORT        BOARD_I2C1_PORT
#define I2C_SCL_PIN     BOARD_I2C1_SCL_PIN
#define I2C_SDA_PIN     BOARD_I2C1_SDA_PIN

/* CTL1: PB10 bits 8-11, PB11 bits 12-15 */
#define I2C_SDA_CTL_SHIFT  12U
#define I2C_SCL_CTL_SHIFT  8U

#define I2C_SCL_HIGH()  GPIO_BOP(I2C_PORT) = I2C_SCL_PIN
#define I2C_SCL_LOW()   GPIO_BC(I2C_PORT)  = I2C_SCL_PIN

#define I2C_SDA_HIGH()  GPIO_BOP(I2C_PORT) = I2C_SDA_PIN
#define I2C_SDA_LOW()   GPIO_BC(I2C_PORT)  = I2C_SDA_PIN
#define I2C_SDA_READ()  ((GPIO_ISTAT(I2C_PORT) & I2C_SDA_PIN) != 0U)

#define I2C_ACK    0
#define I2C_NOACK  1

void i2c_io_init(void);
void i2c_sda_output(void);
void i2c_sda_input(void);
void i2c_delay(void);
void i2c_start(void);
void i2c_stop(void);
void i2c_put_ack(uint8_t Ack);
uint8_t i2c_get_ack(void);
uint8_t i2c_write_byte(uint8_t Data);
uint8_t i2c_read_byte(void);
uint8_t i2c_write(uint8_t chip_addr, uint8_t *ptr, uint8_t length);
uint8_t i2c_read(uint8_t chip_addr, uint8_t *ptr, uint8_t length);
uint8_t i2c_write_single(uint8_t chip_addr, uint8_t Data);
uint8_t i2c_burst_write(uint8_t chip_addr, uint8_t reg_addr, uint8_t *ptr, uint8_t length);
uint8_t i2c_burst_read(uint8_t chip_addr, uint8_t reg_addr, uint8_t *ptr, uint8_t length);

#endif
