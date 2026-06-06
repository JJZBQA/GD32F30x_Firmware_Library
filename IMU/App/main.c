#include "ch.h"
#include "gd32f30x.h"
#include "board/board.h"
#include "app_led.h"
#include "main_threads.h"
#include "systick.h"
#include "spi0.h"
#include "core_debug.h"
#include <stdio.h>

int main(void)
{
    dwt_init();
    board_dbg_uart_init();
    led_init();

    printf("\r\n========================================\r\n");
    printf("  ChibiOS/RT Boot Test (GD32F303CBT6)\r\n");
    printf("  Target: GD32F30X_HD\r\n");
    printf("  CPU:    Cortex-M4F @ %u Hz\r\n", rcu_clock_freq_get(CK_SYS));
    printf("========================================\r\n\r\n");

    systick_config();
    spi0_init();  // 先初始化SPI

    printf("[main] starting ChibiOS kernel...\r\n");
    chSysInit();
    printf("[main] kernel started, creating threads...\r\n");

    chThdCreateStatic(wa_blink, sizeof(wa_blink), NORMALPRIO + 1,
                      blink_print_thread, NULL);
    chThdCreateStatic(wa_fusion, sizeof(wa_fusion), NORMALPRIO + 1,
                      sensor_fusion_thread, NULL);

    while (true)
    {
        chThdYield();
    }
}
