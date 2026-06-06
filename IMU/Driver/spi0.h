#pragma once
#include "gd32f30x.h"
#include "board/board.h"
#include "ch.h"

/* SPI0 pin mapping (from board.h) */
#define SPI0_CS_PORT    BOARD_SPI0_PORT
#define SPI0_CS_PIN     BOARD_SPI0_CS_PIN
#define SPI0_SCK_PIN    BOARD_SPI0_SCK_PIN
#define SPI0_MISO_PIN   BOARD_SPI0_MISO_PIN
#define SPI0_MOSI_PIN   BOARD_SPI0_MOSI_PIN

extern mutex_t spi_mtx;

void    spi0_init(void);
void    spi0_lock_bus(void);
void    spi0_unlock_bus(void);
void    spi0_cs_low(void);
void    spi0_cs_high(void);
uint8_t spi0_tx_rx_byte(uint8_t data);
