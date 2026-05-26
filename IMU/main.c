/*!
    \file    main.c
    \brief   main program

    \version 2026-2-6, V3.0.3, firmware for GD32F30x
*/

#include "gd32f30x.h"
#include "systick.h"
#include "core_debug.h"
#include "gd32f303CB_eval.h"
#include "esp01s/esp01s.h"

int main(void)
{
    systick_config();
    dwt_init();
    SCB->SHCSR |= SCB_SHCSR_MEMFAULTENA_Msk | SCB_SHCSR_BUSFAULTENA_Msk | SCB_SHCSR_USGFAULTENA_Msk;
    gd_eval_com_init(EVAL_COM0);

    delay_1ms(500);

    printf("\r\n=== ESP01s AT Driver Test ===\r\n");

    if (esp01s_init() != ESP_OK)
    {
        printf("[ERR] ESP init failed\r\n");
        while (1)
            ;
    }
    printf("[OK] ESP init done\r\n");

    if (esp01s_wifi_connect() != ESP_OK)
    {
        printf("[ERR] WiFi connect failed\r\n");
        while (1)
            ;
    }
    printf("[OK] WiFi connected, IP: %s\r\n", esp01s_get_ip());

    if (esp01s_tcp_server_start() != ESP_OK)
    {
        printf("[ERR] TCP server start failed\r\n");
        while (1)
            ;
    }
    printf("[OK] TCP server on port %d\r\n", ESP01S_PORT);

    esp01s_mdns_start();

    printf("\r\nWaiting for TCP client...\r\n");

    while (1)
    {
        uint8_t buf[256];
        int32_t len = esp01s_recv(buf, sizeof(buf));
        if (len > 0)
        {
            printf("[TCP DATA] len=%d: %.*s\r\n", len, (int)len, buf);
            esp01s_send(buf, (uint32_t)len);
        }
    }
}
