# lwESP 轻量级 ESP-AT 解析库：使用与调度原理

> 基于 lwESP v1.1.2-dev 源码分析
> 适用场景：GD32F303 (ARM Cortex-M4F) + FreeRTOS + ESP8266/ESP32 AT 固件

---

## 1. 概述

lwESP（Lightweight ESP-AT parser library）是一个纯 C99 编写的、平台无关的 ESP-AT 指令解析库，用于 MCU 通过 UART/SPI 与 ESP8266/ESP32 系列模组通信。它内部封装了完整的 AT 指令收发、响应解析、连接管理、数据缓冲和事件分发机制，向上层应用提供简洁的 C API。

**支持的 ESP 设备**（可在 `lwesp_opts.h` 中开关）：

| 设备 | 配置宏 | AT 最低版本 |
|------|--------|------------|
| ESP8266 | `LWESP_CFG_ESP8266` | 2.2.1 |
| ESP32 | `LWESP_CFG_ESP32` | 3.2.0 |
| ESP32-C2 | `LWESP_CFG_ESP32_C2` | - |
| ESP32-C3 | `LWESP_CFG_ESP32_C3` | - |
| ESP32-C6 | `LWESP_CFG_ESP32_C6` | - |

**关键特性**：
- 事件驱动架构，支持阻塞与非阻塞两种 API 模式
- 内置内存分配器（First-Fit Heap），也可接入外部内存管理
- 连接管理（最多 5 路并发连接，可配置）
- 可裁剪：DNS、Ping、SNTP、mDNS、MQTT、HTTP Server 等均为可选模块
- 标准 `lwesp_netconn` 顺序阻塞 API（类似 lwIP netconn）
- 支持 TCP/TLS/UDP/SSL 连接

---

## 2. 架构分层

lwESP 采用四层架构设计，自底向上为：

```
┌──────────────────────────────────────────────┐
│  Layer 1: Application   (用户应用代码)         │
│  调用 lwesp_conn_start(), lwesp_sta_join() …  │
├──────────────────────────────────────────────┤
│  Layer 2: Middleware     (平台无关核心)         │
│  lwesp.c / lwesp_int.c / lwesp_conn.c        │
│  lwesp_input.c / lwesp_pbuf.c / lwesp_mem.c  │
│  lwesp_timeout.c / lwesp_evt.c               │
│  lwesp_netconn.c / apps/* / cli/*            │
├──────────────────────────────────────────────┤
│  Layer 3: System + Low-Level  (平台相关层)     │
│  ┌──────────────────┐ ┌──────────────────┐   │
│  │ 系统抽象层         │ │  LL 底层驱动      │   │
│  │ lwesp_sys_*.c     │ │ lwesp_ll_*.c     │   │
│  │ 互斥锁/信号量/队列 │ │ UART/SPI 收发     │   │
│  │ 线程/时间          │ │ 硬件复位          │   │
│  └──────────────────┘ └──────────────────┘   │
├──────────────────────────────────────────────┤
│  Layer 4: ESP Physical Device                 │
│  ESP8266 / ESP32 系列模组（运行官方 AT 固件）   │
└──────────────────────────────────────────────┘
```

### 2.1 Middleware 层（勿修改）

`lwesp/src/lwesp/` 下的核心源文件及其职责：

| 文件 | 职责 |
|------|------|
| `lwesp.c` | 初始化、复位、AT 版本检测、核心锁 |
| `lwesp_int.c` (~3042 行) | AT 命令引擎：发送、解析、连接数据收发、回调分发 |
| `lwesp_input.c` | 接收数据输入接口（缓冲/直通两种模式） |
| `lwesp_conn.c` | TCP/UDP/SSL 连接管理 |
| `lwesp_pbuf.c` | 数据包缓冲链（pbuf）管理 |
| `lwesp_mem.c` | First-Fit 堆分配器 |
| `lwesp_timeout.c` | 定时器回调链表 |
| `lwesp_evt.c` | 事件回调注册/注销 |
| `lwesp_threads.c` | 内部双线程（Producer + Process） |
| `lwesp_buff.c` | 环形缓冲区 |

### 2.2 System 层（需移植）

**路径**: `lwesp/src/system/lwesp_sys_*.c`

| 文件 | 适用 RTOS |
|------|-----------|
| `lwesp_sys_freertos.c` | FreeRTOS |
| `lwesp_sys_cmsis_os.c` | CMSIS-OS v1/v2 |
| `lwesp_sys_posix.c` | POSIX pthreads |
| `lwesp_sys_win32.c` | Win32 Threads |
| `lwesp_sys_threadx.c` | ThreadX |

系统层必须提供 11 组接口：互斥锁、信号量、消息队列、线程创建/终止、临界区保护、时间戳。

见第 7 章【移植指南】。

### 2.3 Low-Level 层（需移植）

**路径**: `lwesp/src/system/lwesp_ll_*.c`

| 文件 | 平台 |
|------|------|
| `lwesp_ll_stm32.c` | STM32 通用模板 (UART+DMA+CMSIS-OS) |
| `lwesp_ll_win32.c` | Windows COM 口 |
| `lwesp_ll_posix.c` | POSIX 串口 |
| `lwesp_ll_stm32f769i_discovery.c` | STM32F769I-Discovery 板 |
| `lwesp_ll_stm32h735g_dk_threadx.c` | STM32H735G-DK + ThreadX |

LL 层只需提供两个回调 + 数据接收路径：

- `lwesp_ll_init()` — 初始化 UART/SPI、分配内存、启动接收线程
- `lwesp_ll_deinit()` — 反初始化
- 接收线程将字节送入 `lwesp_input()`（缓冲模式）或 `lwesp_input_process()`（直通模式）

---

## 3. 调度原理（核心）

lwESP 的调度模型是 **事件驱动 + 双线程生产者-消费者**，必须运行在 RTOS 上（`LWESP_CFG_OS` 强制为 1）。

### 3.1 双线程模型

初始化时（`lwesp_init()`），库内部创建两个线程：

```
应用线程                    Producer 线程                Process 线程
  │                            │                            │
  │ lwesp_conn_start(TCP)      │                            │
  │──── lwesp_sys_mbox_put() ──▶  (1)                      │
  │                            │ lock(sync_sem)             │
  │                            │ msg->fn(msg) → 发 AT 指令  │
  │                            │ wait(sync_sem)  ───── (2)  │
  │                            │    │                       │
  │                            │    │    ESP 返回 OK/ERROR   │
  │                            │    │←───────────────── ────  │
  │                            │    │    解析 AT 响应          │
  │                            │    │    触发事件回调           │
  │                            │ unlock(sync_sem)            │
  │◀─── sem_wait(msg->sem) ──── (3)                          │
  │    (阻塞模式)               │                            │
```

**(1) Producer Thread** (`lwesp_threads.c:44-181`):
- 等待 `esp.mbox_producer` 消息队列
- 收到命令消息后锁定 `sync_sem` 信号量，调用命令发起函数
- 等待 Process 线程解锁 `sync_sem`，超时则发送 `LWESP_EVT_CMD_TIMEOUT` 事件
- 阻塞模式下最后释放命令消息上的 `msg->sem` 以唤醒应用线程
- 非阻塞模式下直接释放命令消息

**(2) Process Thread** (`lwesp_threads.c:192-235`):

根据 `LWESP_CFG_INPUT_USE_PROCESS` 有两种行为模式：

| 模式 | 宏值 | 行为 |
|------|------|------|
| **缓冲模式** (默认) | 0 | 等待 `esp.mbox_process` 消息（10ms timeout），调用 `lwespi_process_buffer()` 处理环形缓冲区中累积的数据 |
| **直通模式** | 1 | 无限等待 `esp.mbox_process`，由 LL 层线程直接调用 `lwesp_input_process()` 逐段处理 |

**(3) 应用线程**:
- 调用者（应用线程）可以通过 API 函数的最后一个 `blocking` 参数控制同步/异步行为。
- 阻塞模式：应用线程挂起在 `msg->sem` 上，等待命令完成。
- 非阻塞模式：应用线程立即返回，结果通过回调事件通知。

### 3.2 数据输入路径

ESP 模组通过 UART 不断向 MCU 发送数据，包括：
- **AT 响应**：`OK`, `ERROR`, `+CWJAP:<ssid>`, ...
- **主动上报 (URC)**：`+IPD,<len>:<data>`, `WIFI CONNECTED`, `WIFI DISCONNECTED`, `+TIME_UPDATED`, ...
- **Reset 检测**：`ready`, `SYS LDO...`, `bstart` 等启动序列

LL 层驱动接收数据后，根据配置选择输入路径：

```
路径 A (LWESP_CFG_INPUT_USE_PROCESS == 0)：缓冲模式

  UART Rx → [HW FIFO] → DMA/IRQ → lwesp_input(data, len)
                                         │
                                         ▼
                                   ring buffer (esp.buff)
                                         │
                                   lwesp_sys_mbox_put(esp.mbox_process, NULL)
                                         │
                                         ▼
                                   Process Thread 被唤醒
                                   lwespi_process_buffer()
                                   → lwespi_process() 逐字符解析


路径 B (LWESP_CFG_INPUT_USE_PROCESS == 1)：直通模式

  UART Rx → [HW FIFO] → DMA/IRQ → 自定义接收线程
                                         │
                                   lwesp_core_lock()
                                   lwesp_input_process(data, len)
                                   lwesp_core_unlock()
                                         │
                                         ▼
                                   lwespi_process() 逐字符解析
```

推荐在 RTOS 上使用**直通模式**（路径 B），因为它无需额外的环形缓冲和上下文切换，数据直接在接收线程内解析。

### 3.3 AT 响应解析引擎

`lwesp_int.c` 中的 `lwespi_process()` 函数是字符级状态机解析器，逐字节处理 ESP 发回的所有数据：

核心解析逻辑（`lwesp_int.c:1380-1454`）：

```
每个字节 → 状态机
  ├─ 期望 "OK"       → 匹配 → 设置命令完成标志
  ├─ 期望 "ERROR"    → 匹配 → 设置命令错误标志
  ├─ 期望 "ready"    → 匹配 → 发送 LWESP_EVT_RESET_DETECTED
  ├─ +IPD,<len>:     → 匹配 → 分配 pbuf，接收 <len> 字节载荷
  │                           → 发送 LWESP_EVT_CONN_RECV 事件
  ├─ +CIPSTATUS      → 匹配 → 解析连接状态列表
  ├─ WIFI CONNECTED  → 匹配 → 发送 LWESP_EVT_WIFI_CONNECTED
  ├─ WIFI DISCONNECTED → 匹配 → 发送 LWESP_EVT_WIFI_DISCONNECTED
  ├─ +TIME_UPDATED   → 匹配 → 发送 LWESP_EVT_SNTP_TIME_UPDATED
  └─ 其他            → 丢弃或缓存
```

解析器用 `esp.rbuff`（响应行缓冲）累积字符直到遇到 `\r\n`，然后与期望的模式列表匹配。

### 3.4 定时器调度

`lwesp_timeout.c` 实现了一个**排序链表定时器管理器**：

```c
// 定时器节点结构
typedef struct lwesp_timeout {
    struct lwesp_timeout* next;   // 指向下一个（按剩余时间排序）
    uint32_t time;                // 延迟时间（ms）
    lwesp_timeout_fn fn;          // 回调函数
    void* arg;                    // 回调参数
} lwesp_timeout_t;
```

- `lwesp_timeout_add(time, fn, arg)` — 插入新定时器，按剩余时间排序
- `lwesp_timeout_remove(fn)` — 删除匹配的定时器

**Process 线程的阻塞等待** 使用 `lwespi_get_from_mbox_with_timeout_checks()` 实现：
1. 计算到最近到期定时器的剩余时间
2. 以该时间为超时等待 `mbox_process`
3. 若超时，触发到期定时器的回调
4. 循环检查直到有消息到达或定时器到期

**Keep-Alive 机制**：`lwesp_init()` 在末尾注册一个永久定时器，默认每 1000ms 发送 `LWESP_EVT_KEEP_ALIVE` 事件，用于超时检测和维护。

### 3.5 事件分发

事件通过**全局事件链表**分发（`lwesp_int.c:559-568`）：

```c
lwespr_t lwespi_send_cb(lwesp_evt_type_t type) {
    esp.evt.type = type;
    for (每个注册的 evt_func 节点) {
        节点->fn(&esp.evt);   // 调用回调
    }
    return lwespOK;
}
```

**三种回调注册方式**：

| 方式 | 作用域 | 注册 API |
|------|--------|----------|
| 全局回调 | 所有事件 | `lwesp_init(evt_func, blocking)` + `lwesp_evt_register(fn)` |
| 连接回调 | 单个连接 | `lwesp_conn_start(..., conn_evt_fn, ...)` |
| API 回调 | 单次命令 | API 函数的最后两个参数 `(evt_fn, evt_arg)` |

事件分发优先级：API 回调 → 连接回调 → 全局回调。

---

## 4. 事件类型参考

主要事件类型（定义在 `lwesp_types.h:471-542`）：

| 事件 | 触发条件 |
|------|----------|
| `LWESP_EVT_INIT_FINISH` | 库初始化完成 |
| `LWESP_EVT_RESET_DETECTED` | ESP 复位（检测到 "ready"） |
| `LWESP_EVT_RESET` | 手动复位命令完成 |
| `LWESP_EVT_CMD_TIMEOUT` | 命令超时 |
| `LWESP_EVT_DEVICE_PRESENT` | ESP 在线状态变化 |
| `LWESP_EVT_CONN_ACTIVE` | TCP/UDP 连接建立成功 |
| `LWESP_EVT_CONN_CLOSE` | 连接关闭（本地或远程） |
| `LWESP_EVT_CONN_RECV` | 收到数据 |
| `LWESP_EVT_CONN_SEND` | 数据发送完成 |
| `LWESP_EVT_CONN_ERROR` | 连接失败 |
| `LWESP_EVT_CONN_POLL` | 连接轮询（周期性） |
| `LWESP_EVT_WIFI_CONNECTED` | Station 连接到 AP |
| `LWESP_EVT_WIFI_GOT_IP` | Station 获取到 IP |
| `LWESP_EVT_WIFI_DISCONNECTED` | Station 断开 |
| `LWESP_EVT_WIFI_IP_ACQUIRED` | IP 已读入内部结构 |
| `LWESP_EVT_STA_JOIN_AP` | `AT+CWJAP` 结果 |
| `LWESP_EVT_STA_LIST_AP` | AP 扫描完成 |
| `LWESP_EVT_DNS_HOSTBYNAME` | DNS 解析完成 |
| `LWESP_EVT_PING` | Ping 结果 |
| `LWESP_EVT_SNTP_TIME` | SNTP 时间数据 |
| `LWESP_EVT_KEEP_ALIVE` | 定期心跳 |
| `LWESP_EVT_SERVER` | 服务器状态变化 |
| `LWESP_EVT_AP_CONNECTED_STA` / `_DISCONNECTED_STA` | 软 AP 上 station 接入/断开 |

---

## 5. API 使用方法

### 5.1 初始化流程

```c
#include "lwesp/lwesp.h"

// 全局事件回调（处理连接无关的事件）
static lwespr_t global_evt_func(lwesp_evt_t* evt) {
    switch (lwesp_evt_get_type(evt)) {
        case LWESP_EVT_WIFI_GOT_IP: {
            lwesp_ip_t ip;
            lwesp_sta_copy_ip(&ip, NULL, NULL, NULL);
            printf("Got IP: %d.%d.%d.%d\n", ip.ip[0], ip.ip[1], ip.ip[2], ip.ip[3]);
            break;
        }
        case LWESP_EVT_WIFI_DISCONNECTED:
            printf("WiFi disconnected!\n");
            break;
        default:
            break;
    }
    return lwespOK;
}

void app_init(void) {
    // 1. 初始化库（创建内部线程、注册全局回调）
    lwesp_init(global_evt_func, 1);   // blocking = 1: 等待初始化完成
}
```

### 5.2 Station 模式：连接 WiFi

```c
// 阻塞式：等待 WiFi 连接完成或失败
lwespr_t res = lwesp_sta_join("MyWiFi", "password123", NULL, NULL, 1);
if (res == lwespOK) {
    printf("Joined AP successfully\n");
}
```

### 5.3 TCP 客户端：事件驱动风格

```c
// 连接回调
static lwespr_t conn_callback(lwesp_evt_t* evt) {
    lwesp_conn_p conn = lwesp_conn_get_from_evt(evt);
    uint8_t conn_num = lwesp_conn_getnum(conn);

    switch (lwesp_evt_get_type(evt)) {
        case LWESP_EVT_CONN_ACTIVE: {
            const uint8_t req[] = "GET / HTTP/1.1\r\nHost: example.com\r\n\r\n";
            lwesp_conn_send(conn, req, sizeof(req) - 1, NULL, 0);  // 非阻塞发送
            break;
        }
        case LWESP_EVT_CONN_RECV: {
            lwesp_pbuf_p pbuf = lwesp_evt_conn_recv_get_buff(evt);
            printf("Received %d bytes\n", (int)lwesp_pbuf_length(pbuf, 1));
            lwesp_conn_recved(conn, pbuf);   // 通知库释放 pbuf
            break;
        }
        case LWESP_EVT_CONN_CLOSE:
            printf("Connection %d closed\n", conn_num);
            break;
        case LWESP_EVT_CONN_ERROR:
            printf("Connection failed\n");
            break;
        default:
            break;
    }
    return lwespOK;
}

void start_tcp_client(void) {
    lwesp_conn_start(NULL,                    // conn 句柄输出 (NULL = 自动分配)
                     LWESP_CONN_TYPE_TCP,     // 连接类型
                     "example.com",           // 远端主机
                     80,                      // 端口
                     NULL,                    // 用户参数
                     conn_callback,           // 连接事件回调
                     0);                      // non-blocking
}
```

### 5.4 Netconn 顺序阻塞 API

类似 lwIP 的 `netconn` API，适用于简单的顺序编程风格：

```c
#include "lwesp/lwesp_netconn.h"

void netconn_client_task(void) {
    lwesp_netconn_p nc = lwesp_netconn_new(LWESP_CONN_TYPE_TCP);
    lwesp_netconn_connect(nc, "example.com", 80);

    const char* req = "GET / HTTP/1.1\r\nHost: example.com\r\nConnection: close\r\n\r\n";
    lwesp_netconn_write(nc, req, strlen(req));    // 写入
    lwesp_netconn_flush(nc);                       // 发送

    char buf[256];
    int len;
    do {
        lwesp_netconn_receive(nc, buf, sizeof(buf), &len);
        if (len > 0) process_data(buf, len);
    } while (len > 0);

    lwesp_netconn_close(nc);
    lwesp_netconn_delete(nc);
}
```

### 5.5 内存管理

默认 First-Fit 分配器（`LWESP_CFG_MEM_CUSTOM = 0`）：

```c
#include "lwesp/lwesp_mem.h"

// 在 lwesp_ll_init() 中分配内存
static uint8_t mem_pool[16 * 1024];  // 16KB
const lwesp_mem_region_t regions[] = {{mem_pool, sizeof(mem_pool)}};
lwesp_mem_assignmemory(regions, 1);

// 使用库的内存分配
void* p = lwesp_mem_malloc(100);
lwesp_mem_free(p);
```

---

## 6. 关键配置选项

在项目中创建 `lwesp_opts.h`（复制自 `lwesp_opts_template.h`），覆盖 `lwesp_opt.h` 中的默认值：

```c
#ifndef LWESP_OPTS_HDR_H
#define LWESP_OPTS_HDR_H

// ---- 设备支持 ----
#define LWESP_CFG_ESP8266                  1   // 支持 ESP8266
#define LWESP_CFG_ESP32                    1   // 支持 ESP32

// ---- 连接参数 ----
#define LWESP_CFG_MAX_CONNS                5   // 最大并发连接数
#define LWESP_CFG_CONN_MAX_DATA_LEN      2048  // 单次发送最大字节数
#define LWESP_CFG_CONN_MAX_RECV_BUFF_SIZE 1460 // 每包最大接收缓冲

// ---- 输入模式 ----
#define LWESP_CFG_INPUT_USE_PROCESS        1   // 直通模式（推荐 RTOS）

// ---- 内存 ----
#define LWESP_CFG_MEM_CUSTOM               0   // 使用内部分配器
#define LWESP_CFG_MEM_ALIGNMENT            4

// ---- Station / AP ----
#define LWESP_CFG_MODE_STATION             1
#define LWESP_CFG_MODE_ACCESS_POINT        0   // 不使用 AP 模式

// ---- 可选特性（默认全关） ----
#define LWESP_CFG_DNS                      1
#define LWESP_CFG_SNTP                     0
#define LWESP_CFG_PING                     0
#define LWESP_CFG_NETCONN                  0   // Netconn 顺序 API
#define LWESP_CFG_MQTT                     0

// ---- 调试 ----
#define LWESP_CFG_DBG                    LWESP_DBG_ON
#define LWESP_CFG_DBG_OUT(fmt, ...)  printf("[lwESP] " fmt, ##__VA_ARGS__)

// ---- 其他 ----
#define LWESP_CFG_RESET_ON_INIT            1
#define LWESP_CFG_KEEP_ALIVE               1
#define LWESP_CFG_AT_PORT_BAUDRATE    115200

#endif
```

---

## 7. 移植指南（GD32F303 + FreeRTOS）

移植 lwESP 到新平台需要完成三个部分。

### 7.1 系统抽象层（System Port）

实现 `lwesp_sys.h` 中声明的所有函数，共 11 组：

```
lwesp_sys_init()          — 初始化系统层
lwesp_sys_now()           — 返回当前时间戳 (ms)

lwesp_sys_protect()       — 进入临界区（可重入）
lwesp_sys_unprotect()     — 退出临界区

lwesp_sys_mutex_create()  — 创建递归互斥锁
lwesp_sys_mutex_delete()
lwesp_sys_mutex_lock()
lwesp_sys_mutex_unlock()
lwesp_sys_mutex_isvalid()
lwesp_sys_mutex_invalid()

lwesp_sys_sem_create()    — 创建二进制信号量
lwesp_sys_sem_delete()
lwesp_sys_sem_wait()
lwesp_sys_sem_release()
lwesp_sys_sem_isvalid()
lwesp_sys_sem_invalid()

lwesp_sys_mbox_create()   — 创建消息队列 (void*)
lwesp_sys_mbox_delete()
lwesp_sys_mbox_put()      — 发送（可超时）
lwesp_sys_mbox_get()      — 接收（可超时）
lwesp_sys_mbox_putnow()   — 立即发送
lwesp_sys_mbox_getnow()   — 立即接收（非阻塞）
lwesp_sys_mbox_isvalid()
lwesp_sys_mbox_invalid()

lwesp_sys_thread_create() — 创建线程
lwesp_sys_thread_terminate()
lwesp_sys_thread_yield()
```

对于 **FreeRTOS**，可以直接使用 `lwesp/src/system/lwesp_sys_freertos.c` + `lwesp/src/include/system/port/freertos/lwesp_sys_port.h`，无需修改。

对于 GD32F303 + FreeRTOS（CMSIS-RTOS v2 封装），也可以选择 `lwesp_sys_cmsis_os.c`。

### 7.2 低层驱动（LL Port）

参考 `lwesp_ll_stm32.c` 实现 `lwesp_ll_init()` 和 `lwesp_ll_deinit()`。

**LL 接口结构体**（`lwesp_types.h:693-700`）：

```c
typedef struct {
    lwesp_ll_send_fn send_fn;     // 发送数据到 ESP
    lwesp_ll_reset_fn reset_fn;   // 硬件复位引脚控制 (可选)
    struct {
        uint32_t baudrate;
    } uart;
} lwesp_ll_t;

// send_fn 签名: size_t (*)(const void* data, size_t len)
//   data=NULL, len=0 表示 flush
// reset_fn 签名: uint8_t (*)(uint8_t state)
//   state=0: 拉低 RST, state=1: 拉高 RST
```

**参考实现示例**（GD32 USART + DMA）：

```c
#include "lwesp/lwesp.h"
#include "lwesp/lwesp_input.h"
#include "system/lwesp_ll.h"

static uint8_t mem_pool[0x4000];

static size_t esp_send_data(const void* data, size_t len) {
    if (data == NULL && len == 0) {
        // Flush: 等待 USART 发送完成
        while (usart_flag_get(USART0, USART_FLAG_TC) == RESET);
        return 0;
    }
    for (size_t i = 0; i < len; i++) {
        usart_data_transmit(USART0, ((const uint8_t*)data)[i]);
        while (usart_flag_get(USART0, USART_FLAG_TBE) == RESET);
    }
    return len;
}

static uint8_t esp_reset(uint8_t state) {
    gpio_bit_write(GPIOB, GPIO_PIN_12, state ? SET : RESET);
    return 1;
}

// USART0 RX 中断（或 DMA 完成回调）
void USART0_IRQHandler(void) {
    if (usart_interrupt_flag_get(USART0, USART_INT_FLAG_RBNE) != RESET) {
        uint8_t byte = usart_data_receive(USART0);
        // 直通模式：直接送入解析器
        // 注意：这应在接收线程上下文中调用，而非 ISR
        // 更好的做法：在 ISR 中放入队列，由接收线程处理
    }
}

lwespr_t lwesp_ll_init(lwesp_ll_t* ll) {
    ll->send_fn = esp_send_data;
    ll->reset_fn = esp_reset;
    ll->uart.baudrate = 115200;

    // 分配内存
    const lwesp_mem_region_t regions[] = {{mem_pool, sizeof(mem_pool)}};
    lwesp_mem_assignmemory(regions, LWESP_ARRAYSIZE(regions));

    // 初始化 USART、GPIO、DMA…
    gd_eval_com_init(EVAL_COM0);

    // 创建接收线程（使用系统抽象层 API）
    // lwesp_sys_thread_create("esp_rx", esp_rx_thread, ...);
    return lwespOK;
}

lwespr_t lwesp_ll_deinit(lwesp_ll_t* ll) {
    // 停止 USART、关闭 DMA、终止接收线程
    return lwespOK;
}
```

### 7.3 头文件路径集成

将以下路径加入编译器的 Include Paths：

```
Utilities/Third_Party/lwesp/lwesp/src/include/         ← 公共头文件
Utilities/Third_Party/lwesp/lwesp/src/include/system/  ← 系统抽象层接口
project/                                                ← lwesp_opts.h 所在目录
```

### 7.4 源文件集成

将以下源文件加入工程：

**Middleware 核心**（必须）：
```
lwesp/src/lwesp/lwesp.c
lwesp/src/lwesp/lwesp_int.c
lwesp/src/lwesp/lwesp_input.c
lwesp/src/lwesp/lwesp_conn.c
lwesp/src/lwesp/lwesp_evt.c
lwesp/src/lwesp/lwesp_mem.c
lwesp/src/lwesp/lwesp_pbuf.c
lwesp/src/lwesp/lwesp_threads.c
lwesp/src/lwesp/lwesp_timeout.c
lwesp/src/lwesp/lwesp_buff.c
lwesp/src/lwesp/lwesp_sta.c
lwesp/src/lwesp/lwesp_debug.c          ← 调试输出
```

**可选模块**（按需）：
```
lwesp/src/lwesp/lwesp_ap.c
lwesp/src/lwesp/lwesp_dns.c
lwesp/src/lwesp/lwesp_ping.c
lwesp/src/lwesp/lwesp_sntp.c
lwesp/src/lwesp/lwesp_server.c
lwesp/src/lwesp/lwesp_netconn.c
lwesp/src/api/lwesp_netconn.c
lwesp/src/apps/mqtt/lwesp_mqtt_client.c
```

**系统层**（按 RTOS 选择其一）：
```
lwesp/src/system/lwesp_sys_freertos.c       ← FreeRTOS
lwesp/src/system/lwesp_sys_cmsis_os.c       ← CMSIS-OS v1/v2
```

**低层驱动**（自定义或 STM32 参考）：
```
system/lwesp_ll_gd32.c                      ← 自行实现的 LL 驱动
```

---

## 8. 完整示例：GD32F303 TCP 客户端

以下是一个基于 GD32F303 + FreeRTOS + lwESP 的完整 TCP 客户端流程：

```c
#include "gd32f30x.h"
#include "lwesp/lwesp.h"

/* 全局事件回调 */
static lwespr_t event_handler(lwesp_evt_t* evt) {
    switch (lwesp_evt_get_type(evt)) {
        case LWESP_EVT_INIT_FINISH:
            printf("lwESP initialized\n");
            /* 初始化完成，连接 WiFi */
            lwesp_sta_join("MyWiFi", "password", NULL, NULL, 1);
            break;
        case LWESP_EVT_WIFI_GOT_IP: {
            lwesp_ip_t ip;
            lwesp_sta_copy_ip(&ip, NULL, NULL, NULL);
            printf("IP: %d.%d.%d.%d\n", ip.ip[0], ip.ip[1], ip.ip[2], ip.ip[3]);
            /* 获取 IP 后启动 TCP 连接 */
            lwesp_conn_start(NULL, LWESP_CONN_TYPE_TCP,
                             "192.168.1.100", 8080,
                             NULL, conn_callback, 0);
            break;
        }
        default:
            break;
    }
    return lwespOK;
}

/* 主函数 */
int main(void) {
    systick_config();          // SysTick 1ms 中断
    gd_eval_com_init(EVAL_COM0);  // UART 调试输出

    /* lwESP 初始化 */
    lwesp_init(event_handler, 1);

    /* 主循环：处理其他任务 */
    while (1) {
        // 应用逻辑…
    }
}
```

---

## 9. 注意事项

- **OS 必须启用**：`LWESP_CFG_OS` 必须为 1，lwESP 依赖至少 3 个线程（应用、Producer、Process）。
- **栈大小**：Producer 和 Process 线程各需约 512-1024 字节栈空间。
- **内存消耗**：默认配置下约需 8-20KB RAM（含 16KB pbuf 缓冲 + 1KB 环形缓冲 + 连接数据结构）。
- **AT 固件版本**：ESP8266 需 ≥ v2.2.1，ESP32 需 ≥ v3.2.0，否则 `lwesp_init()` 会失败。
- **中断与线程**：`lwesp_input_process()` 不能在 ISR 中调用，它必须持有 `lwesp_core_lock()`。
- **并发安全**：所有公共 API 在内部通过核心锁保护，应用层无需额外加锁。
- **`lwesp_opts.h`** 需要在 include path 中早于 `lwesp_opt.h` 被搜索到，或者直接放在编译器首先搜索的头文件路径下。

---

## 附录：关键文件路径速查

| 用途 | 路径 |
|------|------|
| 主头文件 | `lwesp/src/include/lwesp/lwesp.h` |
| 类型定义 | `lwesp/src/include/lwesp/lwesp_types.h` |
| 默认配置 | `lwesp/src/include/lwesp/lwesp_opt.h` |
| 配置模板 | `lwesp/src/include/lwesp/lwesp_opts_template.h` |
| 系统抽象接口 | `lwesp/src/include/system/lwesp_sys.h` |
| LL 驱动接口 | `lwesp/src/include/system/lwesp_ll.h` |
| STM32 参考驱动 | `lwesp/src/system/lwesp_ll_stm32.c` |
| FreeRTOS 系统移植 | `lwesp/src/system/lwesp_sys_freertos.c` |
| FreeRTOS 类型定义 | `lwesp/src/include/system/port/freertos/lwesp_sys_port.h` |
| CMSIS-OS 系统移植 | `lwesp/src/system/lwesp_sys_cmsis_os.c` |
| 代码片段 | `lwesp/snippets/` |
| 示例工程 | `lwesp/examples/win32/`, `lwesp/examples/stm32/` |
