#ifndef ESP01S_H
#define ESP01S_H

#include "gd32f30x.h"
#include <string.h>
#include <stdio.h>

#define ESP01S_SSID          "JJYBQA"
#define ESP01S_PWD           "147258369"
#define ESP01S_PORT          3333
#define ESP01S_HOSTNAME      "esp01s"

#define ESP01S_EN_PORT       GPIOA
#define ESP01S_EN_PIN        GPIO_PIN_0
#define ESP01S_RST_PORT      GPIOA
#define ESP01S_RST_PIN       GPIO_PIN_1
#define ESP01S_TX_PORT       GPIOA
#define ESP01S_TX_PIN        GPIO_PIN_2
#define ESP01S_RX_PORT       GPIOA
#define ESP01S_RX_PIN        GPIO_PIN_3
#define ESP01S_USART         USART1
#define ESP01S_IRQn          USART1_IRQn
#define ESP01S_RCU_USART     RCU_USART1
#define ESP01S_RCU_GPIO      RCU_GPIOA

#define ESP01S_RX_BUF_SIZE   2048
#define ESP01S_TX_BUF_SIZE   512
#define ESP01S_AT_TIMEOUT    5000
#define ESP01S_WIFI_TIMEOUT  25000
#define ESP01S_SEND_TIMEOUT  10000

typedef enum {
    ESP_OK = 0,
    ESP_ERR_TIMEOUT,
    ESP_ERR_AT,
    ESP_ERR_WIFI,
    ESP_ERR_TCP,
    ESP_ERR_SEND
} esp_err_t;

esp_err_t esp01s_init(void);
esp_err_t esp01s_wifi_connect(void);
esp_err_t esp01s_tcp_server_start(void);
esp_err_t esp01s_mdns_start(void);
esp_err_t esp01s_send(const uint8_t *data, uint32_t len);
int32_t  esp01s_recv(uint8_t *buf, uint32_t max_len);
void     esp01s_recv_flush(void);
const char* esp01s_get_ip(void);
void     esp01s_irq_rx(uint8_t byte);
void     esp01s_tick(void);

#endif
