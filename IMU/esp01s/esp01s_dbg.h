#ifndef ESP01S_DBG_H
#define ESP01S_DBG_H

#include <stdio.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ========== Level constants ========== */
#define ESP_DBG_NONE    0
#define ESP_DBG_ERR     1
#define ESP_DBG_WRN     2
#define ESP_DBG_INF     3
#define ESP_DBG_USR     4
#define ESP_DBG_DBG     5

/* ========== Global level (default: 0 = all off) ========== */
#ifndef ESP_DBG_LVL
#define ESP_DBG_LVL     ESP_DBG_NONE
#endif

/* ========== Per-tag level (default: follow global) ========== */
#ifndef ESP_DBG_INIT
#define ESP_DBG_INIT    ESP_DBG_LVL
#endif
#ifndef ESP_DBG_AT
#define ESP_DBG_AT      ESP_DBG_LVL
#endif
#ifndef ESP_DBG_WIFI
#define ESP_DBG_WIFI    ESP_DBG_LVL
#endif
#ifndef ESP_DBG_TCP
#define ESP_DBG_TCP     ESP_DBG_LVL
#endif

/* ========== Output interface (default: printf) ========== */
#ifndef ESP_PRINTF
#define ESP_PRINTF      printf
#endif

/* ========== Tag: INIT ========== */
#if ESP_DBG_INIT >= ESP_DBG_ERR
#define ESP_INIT_ERR(fmt, ...)  ESP_PRINTF("[INIT][ERR] " fmt "\r\n", ##__VA_ARGS__)
#else
#define ESP_INIT_ERR(fmt, ...)
#endif
#if ESP_DBG_INIT >= ESP_DBG_WRN
#define ESP_INIT_WRN(fmt, ...)  ESP_PRINTF("[INIT][WRN] " fmt "\r\n", ##__VA_ARGS__)
#else
#define ESP_INIT_WRN(fmt, ...)
#endif
#if ESP_DBG_INIT >= ESP_DBG_INF
#define ESP_INIT_INF(fmt, ...)  ESP_PRINTF("[INIT][INF] " fmt "\r\n", ##__VA_ARGS__)
#else
#define ESP_INIT_INF(fmt, ...)
#endif
#if ESP_DBG_INIT >= ESP_DBG_USR
#define ESP_INIT_USR(fmt, ...)  ESP_PRINTF("[INIT][USR] " fmt "\r\n", ##__VA_ARGS__)
#else
#define ESP_INIT_USR(fmt, ...)
#endif
#if ESP_DBG_INIT >= ESP_DBG_DBG
#define ESP_INIT_DBG(fmt, ...)  ESP_PRINTF("[INIT][DBG] " fmt "\r\n", ##__VA_ARGS__)
#else
#define ESP_INIT_DBG(fmt, ...)
#endif

/* ========== Tag: AT ========== */
#if ESP_DBG_AT >= ESP_DBG_ERR
#define ESP_AT_ERR(fmt, ...)    ESP_PRINTF("[AT][ERR] " fmt "\r\n", ##__VA_ARGS__)
#else
#define ESP_AT_ERR(fmt, ...)
#endif
#if ESP_DBG_AT >= ESP_DBG_WRN
#define ESP_AT_WRN(fmt, ...)    ESP_PRINTF("[AT][WRN] " fmt "\r\n", ##__VA_ARGS__)
#else
#define ESP_AT_WRN(fmt, ...)
#endif
#if ESP_DBG_AT >= ESP_DBG_INF
#define ESP_AT_INF(fmt, ...)    ESP_PRINTF("[AT][INF] " fmt "\r\n", ##__VA_ARGS__)
#else
#define ESP_AT_INF(fmt, ...)
#endif
#if ESP_DBG_AT >= ESP_DBG_USR
#define ESP_AT_USR(fmt, ...)    ESP_PRINTF("[AT][USR] " fmt "\r\n", ##__VA_ARGS__)
#else
#define ESP_AT_USR(fmt, ...)
#endif
#if ESP_DBG_AT >= ESP_DBG_DBG
#define ESP_AT_DBG(fmt, ...)    ESP_PRINTF("[AT][DBG] " fmt "\r\n", ##__VA_ARGS__)
#else
#define ESP_AT_DBG(fmt, ...)
#endif

/* ========== Tag: WIFI ========== */
#if ESP_DBG_WIFI >= ESP_DBG_ERR
#define ESP_WIFI_ERR(fmt, ...)  ESP_PRINTF("[WIFI][ERR] " fmt "\r\n", ##__VA_ARGS__)
#else
#define ESP_WIFI_ERR(fmt, ...)
#endif
#if ESP_DBG_WIFI >= ESP_DBG_WRN
#define ESP_WIFI_WRN(fmt, ...)  ESP_PRINTF("[WIFI][WRN] " fmt "\r\n", ##__VA_ARGS__)
#else
#define ESP_WIFI_WRN(fmt, ...)
#endif
#if ESP_DBG_WIFI >= ESP_DBG_INF
#define ESP_WIFI_INF(fmt, ...)  ESP_PRINTF("[WIFI][INF] " fmt "\r\n", ##__VA_ARGS__)
#else
#define ESP_WIFI_INF(fmt, ...)
#endif
#if ESP_DBG_WIFI >= ESP_DBG_USR
#define ESP_WIFI_USR(fmt, ...)  ESP_PRINTF("[WIFI][USR] " fmt "\r\n", ##__VA_ARGS__)
#else
#define ESP_WIFI_USR(fmt, ...)
#endif
#if ESP_DBG_WIFI >= ESP_DBG_DBG
#define ESP_WIFI_DBG(fmt, ...)  ESP_PRINTF("[WIFI][DBG] " fmt "\r\n", ##__VA_ARGS__)
#else
#define ESP_WIFI_DBG(fmt, ...)
#endif

/* ========== Tag: TCP ========== */
#if ESP_DBG_TCP >= ESP_DBG_ERR
#define ESP_TCP_ERR(fmt, ...)   ESP_PRINTF("[TCP][ERR] " fmt "\r\n", ##__VA_ARGS__)
#else
#define ESP_TCP_ERR(fmt, ...)
#endif
#if ESP_DBG_TCP >= ESP_DBG_WRN
#define ESP_TCP_WRN(fmt, ...)   ESP_PRINTF("[TCP][WRN] " fmt "\r\n", ##__VA_ARGS__)
#else
#define ESP_TCP_WRN(fmt, ...)
#endif
#if ESP_DBG_TCP >= ESP_DBG_INF
#define ESP_TCP_INF(fmt, ...)   ESP_PRINTF("[TCP][INF] " fmt "\r\n", ##__VA_ARGS__)
#else
#define ESP_TCP_INF(fmt, ...)
#endif
#if ESP_DBG_TCP >= ESP_DBG_USR
#define ESP_TCP_USR(fmt, ...)   ESP_PRINTF("[TCP][USR] " fmt "\r\n", ##__VA_ARGS__)
#else
#define ESP_TCP_USR(fmt, ...)
#endif
#if ESP_DBG_TCP >= ESP_DBG_DBG
#define ESP_TCP_DBG(fmt, ...)   ESP_PRINTF("[TCP][DBG] " fmt "\r\n", ##__VA_ARGS__)
#else
#define ESP_TCP_DBG(fmt, ...)
#endif

#ifdef __cplusplus
}
#endif

#endif
