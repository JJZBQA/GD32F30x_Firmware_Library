#include "board.h"
#include <stdio.h>

/* ====================== LED ====================== */

void board_led_init(void)
{
    rcu_periph_clock_enable(LED_GPIO_CLK);
    gpio_init(LED_GPIO_PORT, GPIO_MODE_OUT_PP, GPIO_OSPEED_50MHZ, LED_PIN);
    GPIO_BC(LED_GPIO_PORT) = LED_PIN;
}

void board_led_on(void)
{
    GPIO_BC(LED_GPIO_PORT) = LED_PIN;
}

void board_led_off(void)
{
    GPIO_BOP(LED_GPIO_PORT) = LED_PIN;
}

void board_led_toggle(void)
{
    gpio_bit_write(LED_GPIO_PORT, LED_PIN,
                   (bit_status)(1 - gpio_input_bit_get(LED_GPIO_PORT, LED_PIN)));
}

/* ====================== UART ====================== */

void board_dbg_uart_init(void)
{
    rcu_periph_clock_enable(BOARD_DBG_UART_GPIO_CLK);
    rcu_periph_clock_enable(BOARD_DBG_UART_CLK);

    gpio_init(BOARD_DBG_UART_GPIO_PORT, GPIO_MODE_AF_PP, GPIO_OSPEED_50MHZ, BOARD_DBG_UART_TX_PIN);
    gpio_init(BOARD_DBG_UART_GPIO_PORT, GPIO_MODE_IN_FLOATING, GPIO_OSPEED_50MHZ, BOARD_DBG_UART_RX_PIN);

    usart_deinit(BOARD_DBG_UART);
    usart_baudrate_set(BOARD_DBG_UART, BOARD_DBG_UART_BAUD);
    usart_receive_config(BOARD_DBG_UART, USART_RECEIVE_ENABLE);
    usart_transmit_config(BOARD_DBG_UART, USART_TRANSMIT_ENABLE);
    usart_enable(BOARD_DBG_UART);
}

/* ====================== printf retarget ====================== */

#if defined(__GNUC__) && !defined(__clang__)
int __io_putchar(int ch)
{
    usart_data_transmit(BOARD_DBG_UART, (uint8_t)ch);
    while (RESET == usart_flag_get(BOARD_DBG_UART, USART_FLAG_TBE))
        ;
    return ch;
}
#else
int fputc(int ch, FILE *f)
{
    usart_data_transmit(BOARD_DBG_UART, (uint8_t)ch);
    while (RESET == usart_flag_get(BOARD_DBG_UART, USART_FLAG_TBE))
        ;
    return ch;
}
#endif
