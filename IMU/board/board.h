#ifndef BOARD_H
#define BOARD_H

#ifdef __cplusplus
extern "C" {
#endif

#include "gd32f30x.h"

/* ====================== Pin Mappings ====================== */

/* LED on PC13 (active high) */
#define LED_PIN                 GPIO_PIN_13
#define LED_GPIO_PORT           GPIOC
#define LED_GPIO_CLK            RCU_GPIOC

/* UART0 (PA9-TX, PA10-RX) */
#define BOARD_DBG_UART              USART0
#define BOARD_DBG_UART_CLK          RCU_USART0
#define BOARD_DBG_UART_TX_PIN       GPIO_PIN_9
#define BOARD_DBG_UART_RX_PIN       GPIO_PIN_10
#define BOARD_DBG_UART_GPIO_PORT    GPIOA
#define BOARD_DBG_UART_GPIO_CLK     RCU_GPIOA
#define BOARD_DBG_UART_BAUD         921600U

/* SPI0: BMI323 on PA4(CS) PA5(SCK) PA6(MISO) PA7(MOSI) */
#define BOARD_SPI0_PORT             GPIOA
#define BOARD_SPI0_CLK              RCU_GPIOA
#define BOARD_SPI0_CS_PIN           GPIO_PIN_4
#define BOARD_SPI0_SCK_PIN          GPIO_PIN_5
#define BOARD_SPI0_MISO_PIN         GPIO_PIN_6
#define BOARD_SPI0_MOSI_PIN         GPIO_PIN_7

/* BMP280 SPI CS on PA8 (shared SPI0 bus with BMI323) */
#define BMP280_CS_PIN               GPIO_PIN_8
#define BMP280_CS_PORT              GPIOA

/* I2C0 (HW): PB6(SCL) PB7(SDA) */
#define BOARD_I2C0_PORT             GPIOB
#define BOARD_I2C0_CLK              RCU_GPIOB
#define BOARD_I2C0_SCL_PIN          GPIO_PIN_6
#define BOARD_I2C0_SDA_PIN          GPIO_PIN_7

/* I2C1 (bit-bang): HP206W on PB10(SCL) PB11(SDA) */
#define BOARD_I2C1_PORT             GPIOB
#define BOARD_I2C1_CLK              RCU_GPIOB
#define BOARD_I2C1_SCL_PIN          GPIO_PIN_10
#define BOARD_I2C1_SDA_PIN          GPIO_PIN_11

/* ====================== LED API ====================== */

void board_led_init(void);
void board_led_on(void);
void board_led_off(void);
void board_led_toggle(void);

/* ====================== UART API ====================== */

void board_dbg_uart_init(void);
void board_print_init(void);
void board_print_lock(void);
void board_print_unlock(void);

#ifdef __cplusplus
}
#endif

#endif /* BOARD_H */
