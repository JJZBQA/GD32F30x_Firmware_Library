#include "ch.h"
#include "gd32f30x.h"
#include "board/board.h"
#include "app_led.h"
#include "main_threads.h"
#include "flashdb_demo.h"
#include "systick.h"
#include "spi0.h"
#include "core_debug.h"
#include "flashdb_port.h"
#include <stdio.h>

int main(void)
{
    board_dbg_uart_init();
    led_init();

    printf("\r\n========================================\r\n");
    printf("  ChibiOS/RT Boot Test (GD32F303CBT6)\r\n");
    printf("  Target: GD32F30X_HD\r\n");
    printf("  CPU:    Cortex-M4F @ %u Hz\r\n", rcu_clock_freq_get(CK_SYS));
    printf("========================================\r\n\r\n");

    printf("[main] starting ChibiOS kernel...\r\n");
    chSysInit();
    spi0_init();
    systick_config();
    printf("[main] kernel started, creating threads...\r\n");
    flashdb_init();
    printf("[main] FlashDB initialized\r\n");
    chThdCreateStatic(wa_blink, sizeof(wa_blink), NORMALPRIO + 1,
                      blink_print_thread, NULL);
    // chThdCreateStatic(wa_imu_print, sizeof(wa_imu_print), NORMALPRIO,
    //                   imu_print_thread, NULL);
    // chThdCreateStatic(wa_fusion_eskf, sizeof(wa_fusion_eskf), NORMALPRIO + 3,
    //                   sensor_fusion_eskf_thread, NULL);
    chThdCreateStatic(wa_flashdb_demo, sizeof(wa_flashdb_demo), NORMALPRIO,
                      flashdb_demo_thread, NULL);

    while (true)
    {
        chThdYield();
    }
}