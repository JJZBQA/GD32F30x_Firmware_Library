#include "esp01s.h"
#include "systick.h"
#define ESP_DBG_LVL  5
#include "esp01s_dbg.h"

#define BUF_SIZE  ESP01S_RX_BUF_SIZE
#define BUF_MASK  (BUF_SIZE - 1)

static volatile struct {
    uint8_t buf[BUF_SIZE];
    volatile uint16_t head;
    volatile uint16_t tail;
} s_rx;

static volatile uint32_t s_tick;
static char s_ip[24] = "0.0.0.0";

/* esp01s_recv() state machine variables (file-scope so we can reset them) */
static uint8_t s_recv_state = 0;
static uint8_t s_recv_link_id = 0;
static uint16_t s_recv_data_len = 0;
static uint16_t s_recv_data_cnt = 0;



static int rx_read(void)
{
    if (s_rx.tail == s_rx.head)
        return -1;
    uint8_t c = s_rx.buf[s_rx.tail];
    s_rx.tail = (s_rx.tail + 1) & BUF_MASK;
    return c;
}

static int rx_peek(void)
{
    if (s_rx.tail == s_rx.head)
        return -1;
    return s_rx.buf[s_rx.tail];
}

static uint16_t rx_available(void)
{
    return (uint16_t)((s_rx.head - s_rx.tail) & BUF_MASK);
}

static void usart_send_byte(uint8_t byte)
{
    usart_data_transmit(ESP01S_USART, (uint16_t)byte);
    while (usart_flag_get(ESP01S_USART, USART_FLAG_TC) == RESET);
}

static void usart_send_str(const char *str)
{
    while (*str)
        usart_send_byte((uint8_t)*str++);
}

/* check if main ring buffer starts with a prefix string */
static int rx_starts_with(const char *s)
{
    uint16_t idx = s_rx.tail;
    for (const char *p = s; *p; p++) {
        if (idx == s_rx.head) return 0;
        if (s_rx.buf[idx] != (uint8_t)*p) return 0;
        idx = (idx + 1) & BUF_MASK;
    }
    return 1;
}
/* check for digit 0-4 at head of ring buffer (client event start) */
static int rx_starts_digit(void) {
    if (rx_available() == 0) return 0;
    uint8_t c = s_rx.buf[s_rx.tail];
    return (c >= '0' && c <= '4');
}

static void rx_flush(void)
{
    s_rx.head = 0;
    s_rx.tail = 0;
}

void esp01s_tick(void)
{
    s_tick++;
}

void esp01s_irq_rx(uint8_t byte)
{
    uint16_t next = (s_rx.head + 1) & BUF_MASK;
    if (next != s_rx.tail) {
        s_rx.buf[s_rx.head] = byte;
        s_rx.head = next;
    }
}

int32_t esp01s_recv(uint8_t *buf, uint32_t max_len);

static esp_err_t at_wait_ok(uint32_t timeout_ms)
{
    uint32_t start = s_tick;
    char sbuf[64];
    uint16_t si = 0;

    while ((s_tick - start) < timeout_ms) {
        int c = rx_read();
        if (c < 0)
            continue;

        sbuf[si++] = (char)c;

        if (c == '\n' || si >= sizeof(sbuf) - 1) {
            sbuf[si] = '\0';
            ESP_AT_DBG("%s", sbuf);

            char *p = sbuf;
            while (*p == '\r' || *p == '\n')
                p++;

            if (p[0] == 'O' && p[1] == 'K' && (p[2] == '\r' || p[2] == '\n' || p[2] == '\0'))
                return ESP_OK;
            if (p[0] == 'E' && p[1] == 'R' && p[2] == 'R' && p[3] == 'O' && p[4] == 'R')
                return ESP_ERR_AT;
            if (p[0] == 'F' && p[1] == 'A' && p[2] == 'I' && p[3] == 'L')
                return ESP_ERR_AT;
            if (strstr(sbuf, "SEND OK") != NULL)
                return ESP_OK;
            if (strstr(sbuf, "SEND FAIL") != NULL)
                return ESP_ERR_AT;
            if (strstr(sbuf, "ALREADY CONNECTED") != NULL)
                return ESP_OK;

            si = 0;
        }
    }
    return ESP_ERR_TIMEOUT;
}

static esp_err_t at_wait_prompt(uint32_t timeout_ms)
{
    uint32_t start = s_tick;
    while ((s_tick - start) < timeout_ms) {
        int c = rx_read();
        if (c < 0)
            continue;
        if (c == '>') {
            ESP_AT_DBG(">");
            return ESP_OK;
        }
    }
    return ESP_ERR_TIMEOUT;
}

static esp_err_t at_cmd(const char *cmd, uint32_t timeout_ms)
{
    rx_flush();
    ESP_AT_DBG("[AT] %s", cmd);
    usart_send_str(cmd);
    usart_send_str("\r\n");
    return at_wait_ok(timeout_ms);
}

static esp_err_t at_cmd_flush(const char *cmd, uint32_t timeout_ms)
{
    rx_flush();
    usart_send_str(cmd);
    usart_send_str("\r\n");
    uint32_t start = s_tick;
    while ((s_tick - start) < timeout_ms) {
        rx_read();
    }
    return ESP_OK;
}

static void esp_gpio_init(void)
{
    rcu_periph_clock_enable(ESP01S_RCU_GPIO);

    gpio_init(ESP01S_EN_PORT, GPIO_MODE_OUT_PP, GPIO_OSPEED_50MHZ, ESP01S_EN_PIN);
    gpio_init(ESP01S_RST_PORT, GPIO_MODE_OUT_PP, GPIO_OSPEED_50MHZ, ESP01S_RST_PIN);
    gpio_init(ESP01S_TX_PORT, GPIO_MODE_AF_PP, GPIO_OSPEED_50MHZ, ESP01S_TX_PIN);
    gpio_init(ESP01S_RX_PORT, GPIO_MODE_IN_FLOATING, GPIO_OSPEED_50MHZ, ESP01S_RX_PIN);
}

static void esp_usart_init(void)
{
    rcu_periph_clock_enable(ESP01S_RCU_USART);

    usart_deinit(ESP01S_USART);
    usart_baudrate_set(ESP01S_USART, 115200U);
    usart_word_length_set(ESP01S_USART, USART_WL_8BIT);
    usart_stop_bit_set(ESP01S_USART, USART_STB_1BIT);
    usart_parity_config(ESP01S_USART, USART_PM_NONE);
    usart_transmit_config(ESP01S_USART, USART_TRANSMIT_ENABLE);
    usart_receive_config(ESP01S_USART, USART_RECEIVE_ENABLE);
    usart_interrupt_enable(ESP01S_USART, USART_INT_RBNE);
    usart_enable(ESP01S_USART);

    nvic_irq_enable(ESP01S_IRQn, 4, 0);  // 4: priority, 0: subpriority ,必须要低于SysTick_IRQn
}

static void esp_reset(void)
{
    gpio_bit_reset(ESP01S_RST_PORT, ESP01S_RST_PIN);
    gpio_bit_reset(ESP01S_EN_PORT, ESP01S_EN_PIN);
    delay_1ms(100);
    gpio_bit_set(ESP01S_RST_PORT, ESP01S_RST_PIN);
    delay_1ms(200);
    gpio_bit_set(ESP01S_EN_PORT, ESP01S_EN_PIN);
    delay_1ms(1500);
}

static void esp_drain(uint32_t ms)
{
    uint32_t start = s_tick;
    while ((s_tick - start) < ms) {
        rx_read();
    }
}

esp_err_t esp01s_init(void)
{
    ESP_INIT_INF("[ESP01s] Init...");

    esp_gpio_init();
    esp_usart_init();
    rx_flush();

    esp_reset();

    ESP_INIT_INF("[ESP01s] Hardware ready");
    return ESP_OK;
}

esp_err_t esp01s_wifi_connect(void)
{
    int retry = 0;

    ESP_AT_INF("[ESP01s] AT handshake...");
    for (retry = 0; retry < 3; retry++) {
        if (at_cmd("AT", 2000) == ESP_OK)
            break;
        ESP_AT_WRN("[ESP01s] Retry %d...", retry + 1);
    }
    if (retry >= 3)
        return ESP_ERR_AT;

    at_cmd("ATE0", 1000);

    ESP_WIFI_INF("[ESP01s] Setting Station mode...");
    if (at_cmd("AT+CWMODE=1", 2000) != ESP_OK)
        return ESP_ERR_AT;

    ESP_WIFI_INF("[ESP01s] Connecting to \"%s\"...", ESP01S_SSID);
    char cmd[96];
    snprintf(cmd, sizeof(cmd), "AT+CWJAP=\"%s\",\"%s\"", ESP01S_SSID, ESP01S_PWD);
    if (at_cmd(cmd, ESP01S_WIFI_TIMEOUT) != ESP_OK)
        return ESP_ERR_WIFI;

    ESP_WIFI_INF("[ESP01s] Getting IP...");
    rx_flush();
    usart_send_str("AT+CIFSR\r\n");
    uint32_t start = s_tick;
    uint16_t si = 0;
    char resp[128];
    memset(resp, 0, sizeof(resp));
    while ((s_tick - start) < 3000 && si < sizeof(resp) - 1) {
        int c = rx_read();
        if (c >= 0) {
            resp[si++] = (char)c;
            if (c == '\n' && si >= 3 && resp[si - 3] == 'K')
                break;
        }
    }

    char *ip = strstr(resp, "STAIP,");
    if (ip) {
        ip += 7;
        char *end = strchr(ip, '"');
        if (end && (uint32_t)(end - ip) < sizeof(s_ip) - 1) {
            memcpy(s_ip, ip, (uint32_t)(end - ip));
            s_ip[end - ip] = '\0';
        }
    }

    ESP_WIFI_USR("[ESP01s] IP: %s", s_ip);
    return ESP_OK;
}

esp_err_t esp01s_tcp_server_start(void)
{
    ESP_TCP_INF("[ESP01s] Enable multi-connect...");
    if (at_cmd("AT+CIPMUX=1", 2000) != ESP_OK)
        return ESP_ERR_TCP;

    ESP_TCP_INF("[ESP01s] Starting TCP Server on port %d...", ESP01S_PORT);
    char cmd[48];
    snprintf(cmd, sizeof(cmd), "AT+CIPSERVER=1,%d", ESP01S_PORT);
    if (at_cmd(cmd, 3000) != ESP_OK)
        return ESP_ERR_TCP;

    at_cmd("AT+CIPTCPOPT=0,1,0", 1000);

    ESP_TCP_INF("[ESP01s] TCP Server ready");
    return ESP_OK;
}

esp_err_t esp01s_mdns_start(void)
{
    ESP_AT_INF("[ESP01s] Starting mDNS...");
    char cmd[80];
    snprintf(cmd, sizeof(cmd), "AT+MDNS=1,\"%s\",\"_tcp\",%d", ESP01S_HOSTNAME, ESP01S_PORT);
    esp_err_t ret = at_cmd(cmd, 3000);
    if (ret == ESP_OK) {
        ESP_AT_INF("[ESP01s] mDNS: %s.local", ESP01S_HOSTNAME);
    } else {
        ESP_AT_WRN("[ESP01s] mDNS not supported or failed, using IP only");
    }
    return ret;
}

esp_err_t esp01s_send(const uint8_t *data, uint32_t len)
{
    char cmd[32];
    int sn = snprintf(cmd, sizeof(cmd), "AT+CIPSENDEX=0,%lu", (unsigned long)len);
    if (sn < 0 || sn >= (int)sizeof(cmd))
        return ESP_ERR_SEND;

    ESP_TCP_DBG("[AT] %s", cmd);
    usart_send_str(cmd);
    usart_send_str("\r\n");

    if (at_wait_prompt(ESP01S_SEND_TIMEOUT) != ESP_OK)
        return ESP_ERR_TIMEOUT;

    for (uint32_t i = 0; i < len; i++)
        usart_send_byte(data[i]);

    if (at_wait_ok(ESP01S_SEND_TIMEOUT) != ESP_OK)
        return ESP_ERR_SEND;

    return ESP_OK;
}

void esp01s_recv_flush(void)
{
    s_recv_state = 0;
}

int32_t esp01s_recv(uint8_t *buf, uint32_t max_len)
{
    while (rx_available() > 0) {
        int c = rx_peek();
        if (c < 0)
            break;

        switch (s_recv_state) {
        case 0:
            if (c == '+') {
                s_recv_state = 1;
                goto consume;
            }
            if (c == '0' || c == '1' || c == '2' || c == '3' || c == '4') {
                s_recv_state = 10;
                goto consume;
            }
            goto consume;

        case 1:
            if (c == 'I') { s_recv_state = 2; goto consume; }
            s_recv_state = 0; break;

        case 2:
            if (c == 'P') { s_recv_state = 3; goto consume; }
            s_recv_state = 0; break;

        case 3:
            if (c == 'D') { s_recv_state = 4; goto consume; }
            s_recv_state = 0; break;

        case 4:
            if (c == ',') { s_recv_state = 5; s_recv_data_len = 0; s_recv_link_id = 0; goto consume; }
            s_recv_state = 0; break;

        case 5:
            if (c >= '0' && c <= '9') { s_recv_link_id = (uint8_t)(s_recv_link_id * 10 + (c - '0')); goto consume; }
            if (c == ',') { s_recv_state = 6; goto consume; }
            s_recv_state = 0; break;

        case 6:
            if (c >= '0' && c <= '9') { s_recv_data_len = (uint16_t)(s_recv_data_len * 10 + (c - '0')); goto consume; }
            if (c == ':') {
                s_recv_state = 7;
                s_recv_data_cnt = 0;
                goto consume;
            }
            s_recv_state = 0; break;

        case 7: {
            int32_t n = rx_read();
            if (n < 0) break;
            if (s_recv_data_cnt < max_len)
                buf[s_recv_data_cnt] = (uint8_t)n;
            s_recv_data_cnt++;
            if (s_recv_data_cnt >= s_recv_data_len) {
                s_recv_state = 0;
                ESP_TCP_INF("[TCP RX] link=%d len=%d", s_recv_link_id, s_recv_data_cnt);
                return (int32_t)s_recv_data_cnt;
            }
            break;
        }

        case 10:
            if (c == ',') { s_recv_state = 11; goto consume; }
            s_recv_state = 0; break;

        case 11:
            if (c == 'C') { s_recv_state = 12; goto consume; }
            s_recv_state = 0; break;

        case 12:
            if (c == 'O' || c == 'L') { s_recv_state = 13; goto consume; }
            s_recv_state = 0; break;

        case 13: {
            char tag[12];
            int nr = 0;
            while (nr < (int)sizeof(tag) - 1 && rx_available() > 0) {
                int d = rx_read();
                if (d < 0 || d == '\r' || d == '\n') break;
                tag[nr++] = (char)d;
            }
            tag[nr] = '\0';
            if (strcmp(tag, "NNECT") == 0)
                ESP_TCP_INF("[ESP] Client %d connected", s_recv_link_id);
            else if (strcmp(tag, "OSED") == 0)
                ESP_TCP_INF("[ESP] Client %d disconnected", s_recv_link_id);
            s_recv_state = 0;
            break;
        }

        default:
            s_recv_state = 0;
            break;
        }
        continue;

    consume:
        rx_read();
    }

    return 0;
}

const char* esp01s_get_ip(void)
{
    return s_ip;
}
