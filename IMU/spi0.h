#pragma once
#include "gd32f30x.h"

/* SPI0 default pins (LQFP48) */
#define SPI0_CS_PORT    GPIOA
#define SPI0_CS_PIN     GPIO_PIN_4
#define SPI0_SCK_PIN    GPIO_PIN_5
#define SPI0_MISO_PIN   GPIO_PIN_6
#define SPI0_MOSI_PIN   GPIO_PIN_7

void    spi0_init(void);
void    spi0_cs_low(void);
void    spi0_cs_high(void);
uint8_t spi0_tx_rx_byte(uint8_t data);