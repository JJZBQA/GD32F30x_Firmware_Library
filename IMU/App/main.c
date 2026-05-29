#include "gd32f30x.h"
#include "systick.h"
#include "gd32f303CB_eval.h"
#include "cmd/cmd.h"
#include "cmd/cmd_imu.h"
#include "core_debug.h"
#include "app_led.h"
#include <stdio.h>

/* ------------------------------------------------------------------ */
/*  Ring buffer for UART RX (ISR → main loop)                        */
/* ------------------------------------------------------------------ */
#define RX_BUF_SIZE  256
static volatile uint8_t rx_buf[RX_BUF_SIZE];
static volatile uint16_t rx_wr = 0, rx_rd = 0;

static void rx_put(uint8_t c)
{
    uint16_t next = (rx_wr + 1) % RX_BUF_SIZE;
    if (next != rx_rd) {
        rx_buf[rx_wr] = c;
        rx_wr = next;
    }
}

static uint8_t rx_get(uint8_t *c)
{
    if (rx_rd == rx_wr) return 0;
    *c = rx_buf[rx_rd];
    rx_rd = (rx_rd + 1) % RX_BUF_SIZE;
    return 1;
}

/* ------------------------------------------------------------------ */
/*  cmd_io_t: write to USART0                                         */
/* ------------------------------------------------------------------ */
static void uart_write(const uint8_t *data, uint32_t len)
{
    for (uint32_t i = 0; i < len; i++) {
        usart_data_transmit(EVAL_COM0, data[i]);
        while (RESET == usart_flag_get(EVAL_COM0, USART_FLAG_TBE));
    }
}

static cmd_io_t io = { .write = uart_write };

/* ------------------------------------------------------------------ */
/*  USART0 IRQ — push byte to ring buffer                             */
/* ------------------------------------------------------------------ */
void USART0_IRQHandler(void)
{
    if (usart_interrupt_flag_get(EVAL_COM0, USART_INT_FLAG_RBNE) != RESET) {
        rx_put((uint8_t)usart_data_receive(EVAL_COM0));
    }
}

/* ------------------------------------------------------------------ */
/*  Main                                                              */
/* ------------------------------------------------------------------ */
int main(void)
{
    systick_config();
    dwt_init();
    gd_eval_com_init(EVAL_COM0);

    /* enable USART0 RX interrupt */
    usart_interrupt_enable(EVAL_COM0, USART_INT_RBNE);
    nvic_irq_enable(USART0_IRQn, 0, 0);

    led_init();

    printf("\r\n========================================\r\n");
    printf("  BMI323 + BMP280 IMU Test\r\n");
    printf("  SPI0: PA4-CS PA5-SCK PA6-MISO PA7-MOSI\r\n");
    printf("  I2C0: PB6-SCL PB7-SDA\r\n");
    printf("  UART: PA9-TX PA10-RX @115200\r\n");
    printf("  Type HELP for commands\r\n");
    printf("========================================\r\n\r\n");

    imu_hal_init();
    bmp_hal_init();
    led_off();

    printf("\r\nReady.\r\n> ");

    uint32_t last_led_ms = 0;

    while (1) {
        /* drain ring buffer into command dispatcher */
        uint8_t c;
        while (rx_get(&c)) {
            char buf[1] = { (char)c };
            cmd_dispatch(buf, 1, &io);
        }

        /* STREAM polling */
        stream_poll();

        /* LED heartbeat (blink every 1s in idle) */
        if (!g_stream.active) {
            uint32_t now = systick_get_ms();
            if (now - last_led_ms > 1000) {
                last_led_ms = now;
                led_off();
            }
        }
    }
}
