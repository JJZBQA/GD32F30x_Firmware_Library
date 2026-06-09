#include "spi0.h"

mutex_t spi_mtx;

void spi0_init(void)
{
    chMtxObjectInit(&spi_mtx);
    rcu_periph_clock_enable(BOARD_SPI0_CLK);
    rcu_periph_clock_enable(RCU_SPI0);

    gpio_init(BOARD_SPI0_PORT, GPIO_MODE_AF_PP, GPIO_OSPEED_50MHZ, SPI0_SCK_PIN | SPI0_MOSI_PIN);
    gpio_init(BOARD_SPI0_PORT, GPIO_MODE_IN_FLOATING, GPIO_OSPEED_50MHZ, SPI0_MISO_PIN);
    gpio_init(BOARD_SPI0_PORT, GPIO_MODE_OUT_PP, GPIO_OSPEED_50MHZ, SPI0_CS_PIN);
    gpio_bit_set(SPI0_CS_PORT, SPI0_CS_PIN);

    spi_parameter_struct spi_cfg;
    spi_struct_para_init(&spi_cfg);
    spi_cfg.device_mode          = SPI_MASTER;
    spi_cfg.trans_mode           = SPI_TRANSMODE_FULLDUPLEX;
    spi_cfg.frame_size           = SPI_FRAMESIZE_8BIT;
    spi_cfg.clock_polarity_phase = SPI_CK_PL_LOW_PH_1EDGE;
    spi_cfg.nss                  = SPI_NSS_SOFT;
    spi_cfg.prescale             = SPI_PSC_16;
    spi_cfg.endian               = SPI_ENDIAN_MSB;
    spi_init(SPI0, &spi_cfg);
    spi_enable(SPI0);
}

void spi0_lock_bus(void)
{
    chMtxLock(&spi_mtx);
}

void spi0_unlock_bus(void)
{
    chMtxUnlock(&spi_mtx);
}

void spi0_cs_low(void)
{
    spi0_lock_bus();
    gpio_bit_reset(SPI0_CS_PORT, SPI0_CS_PIN);
}

void spi0_cs_high(void)
{
    gpio_bit_set(SPI0_CS_PORT, SPI0_CS_PIN);
    spi0_unlock_bus();
}

uint8_t spi0_tx_rx_byte(uint8_t data)
{
    while (RESET == spi_i2s_flag_get(SPI0, SPI_FLAG_TBE));
    spi_i2s_data_transmit(SPI0, data);
    while (RESET == spi_i2s_flag_get(SPI0, SPI_FLAG_RBNE));
    return (uint8_t)spi_i2s_data_receive(SPI0);
}