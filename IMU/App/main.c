#include "gd32f30x.h"
#include "systick.h"
#include "board/board.h"
#include "cmd/cmd.h"
#include "cmd/cmd_imu.h"
#include "core_debug.h"
#include "app_led.h"
#include <stdio.h>
#include "hp206_i2c.h"
#include "hp206_drv.h"

/* ------------------------------------------------------------------ */
/*  Ring buffer for UART RX (ISR → main loop)                        */
/* ------------------------------------------------------------------ */
#define RX_BUF_SIZE 256
static volatile uint8_t rx_buf[RX_BUF_SIZE];
static volatile uint16_t rx_wr = 0, rx_rd = 0;

static void rx_put(uint8_t c)
{
    uint16_t next = (rx_wr + 1) % RX_BUF_SIZE;
    if (next != rx_rd)
    {
        rx_buf[rx_wr] = c;
        rx_wr = next;
    }
}

static uint8_t rx_get(uint8_t *c)
{
    if (rx_rd == rx_wr)
        return 0;
    *c = rx_buf[rx_rd];
    rx_rd = (rx_rd + 1) % RX_BUF_SIZE;
    return 1;
}

/* ------------------------------------------------------------------ */
/*  cmd_io_t: write to USART0                                         */
/* ------------------------------------------------------------------ */
static void uart_write(const uint8_t *data, uint32_t len)
{
    for (uint32_t i = 0; i < len; i++)
    {
        usart_data_transmit(BOARD_DBG_UART, data[i]);
        while (RESET == usart_flag_get(BOARD_DBG_UART, USART_FLAG_TBE))
            ;
    }
}

static cmd_io_t io = {.write = uart_write};

/* ------------------------------------------------------------------ */
/*  USART0 IRQ — push byte to ring buffer                             */
/* ------------------------------------------------------------------ */
void USART0_IRQHandler(void)
{
    if (usart_interrupt_flag_get(BOARD_DBG_UART, USART_INT_FLAG_RBNE) != RESET)
    {
        rx_put((uint8_t)usart_data_receive(BOARD_DBG_UART));
    }
}
/* ------------------------------------------------------------------ */
/*  Main                                                              */
/* ------------------------------------------------------------------ */
int main(void)
{
    systick_config();
    dwt_init();
    board_dbg_uart_init();

    /* enable USART0 RX interrupt */
    usart_interrupt_enable(BOARD_DBG_UART, USART_INT_RBNE);
    nvic_irq_enable(USART0_IRQn, 0, 0);

    led_init();

    printf("\r\n========================================\r\n");
    printf("  BMI323 + BMP280 IMU Test\r\n");
    printf("  SPI0: PA4-CS PA5-SCK PA6-MISO PA7-MOSI\r\n");
    printf("  I2C0: PB6-SCL PB7-SDA\r\n");
    printf("  UART: PA9-TX PA10-RX @115200\r\n");
    printf("  Type HELP for commands\r\n");
    printf("========================================\r\n\r\n");

    /* --- HP206W on I2C1 (PB10/PB11, bit-bang) --- */
    i2c_io_init();
    uint8_t hp206w_ok = 0;
    if (i2c_write_single(HP20X_ADDRESSCMD, HP20X_SOFT_RST))
    {
        delay_1ms(30);
        hp206w_ok = 1;
        printf("[HP206W] found on I2C1 (PB10/PB11)\r\n");
    }
    else
    {
        printf("[HP206W] not found on I2C1\r\n");
    }
    printf("\r\n");

    imu_hal_init();
    bmp_hal_init();
    led_off();

    printf("\r\nReady.\r\n> ");

    uint32_t last_led_ms = 0;
    uint64_t last_time_us = dwt_timestamp_us();
    uint64_t now = dwt_timestamp_us();
    while (1)
    {
        /* drain ring buffer into command dispatcher */
        uint8_t c;
        while (rx_get(&c))
        {
            char buf[1] = {(char)c};
            cmd_dispatch(buf, 1, &io);
        }

        /* STREAM polling */
        stream_poll();
        now = dwt_timestamp_us();
        if (now - last_time_us >= 1000000) // 1s periodic tasks
        {
            last_time_us = now;
            if (hp206w_ok)
            {
                double hp, ha, ht;
                Hp206ReadPressureTemperature(&hp, &ha, &ht);
                printf("  | HP206W: %5.1f %7.1f %5.1f\r\n", ht, hp, ha);
            }
            else
            {
                printf("\r\n");
            }
        }

        /* LED heartbeat (blink every 1s in idle) */
        if (!g_stream.active)
        {
            uint32_t now = systick_get_ms();
            if (now - last_led_ms > 1000)
            {
                last_led_ms = now;
                led_off();
            }
        }
    }
}
