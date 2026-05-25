# ESP8266 AT 命令完整参考手册

> 基于 ESP-AT 官方文档提取整理，适用于 ESP8266 (ESP-01S) 模组
> 提取日期: 2026-05-23

---

## 目录

1. [基础 AT 命令](#1-基础-at-命令)
2. [Wi-Fi AT 命令](#2-wi-fi-at-命令)
3. [TCP/IP AT 命令](#3-tcpip-at-命令)
4. [MQTT AT 命令](#4-mqtt-at-命令)
5. [HTTP AT 命令](#5-http-at-命令)
6. [Web Server AT 命令](#6-web-server-at-命令)
7. [ESP8266 专用信令测试命令](#7-esp8266-专用信令测试命令)
8. [AT 消息报告](#8-at-消息报告)

---

## 1. 基础 AT 命令

### 1.1 AT — 测试 AT 启动

**说明**: 测试 ESP8266 模组是否正常启动，AT 固件是否正常工作。

**命令**:
```
AT
```

**响应**:
```
OK
```

**示例**:
```
AT

OK
```

---

### 1.2 AT+RST — 重启模块

**说明**: 重新启动 ESP8266 模组，所有临时配置将丢失。

**命令**:
```
AT+RST
```

**响应**:
```
OK
```

**示例**:
```
AT+RST

OK
```

---

### 1.3 AT+GMR — 查看版本信息

**说明**: 查询 AT 核心库版本、SDK 版本、编译时间和固件版本。

**命令**:
```
AT+GMR
```

**响应**:
```
<AT version info>
<SDK version info>
<compile time>
<Bin version>
OK
```

**示例**:
```
AT+GMR

AT version:2.2.0.0-dev(ca41ec4 - ESP32 - Sep 16 2020 11:28:17)
SDK version:v4.0.1-193-ge7ac221b4
compile time(98b95fc):Oct 29 2020 11:23:25
Bin version:2.1.0(MINI-1)
OK
```

---

### 1.4 AT+CMD? — 查询所有支持的命令

**说明**: 列出当前固件支持的所有 AT 命令及每种命令类型的支持情况（测试/查询/设置/执行）。

**命令**:
```
AT+CMD?
```

**响应**:
```
+CMD:<index>,<AT command name>,<support test>,<support query>,<support set>,<support execute>
...
OK
```

**示例**:
```
AT+CMD?

+CMD:0,"AT",0,0,1,1
+CMD:1,"AT+RST",0,0,0,1
...
OK
```

---

### 1.5 AT+GSLP — 进入 Deep-sleep 模式

**说明**: 使 ESP8266 进入深度睡眠指定时长（毫秒）。ESP8266 最大约 3 小时，需将 GPIO16 连接至 RST 管脚才能定时唤醒。

**命令**:
```
AT+GSLP=<time>
```

**参数**: `<time>` — 睡眠时长，单位毫秒

**响应**:
```
<time>
OK
```

**示例**:
```
AT+GSLP=5000

5000
OK
```

---

### 1.6 ATE — 开启或关闭 AT 回显功能

**说明**: 控制是否在响应中回显发送的 AT 命令。

**命令**:
```
ATE0   // 关闭回显
ATE1   // 开启回显（默认）
```

**响应**:
```
OK
```

**示例**:
```
ATE0

OK
```

---

### 1.7 AT+RESTORE — 恢复出厂设置

**说明**: 擦除所有保存到 flash 的参数并恢复为默认值，命令执行后自动重启。

**命令**:
```
AT+RESTORE
```

**响应**:
```
OK
```

---

### 1.8 AT+UART_CUR — 设置 UART 当前临时配置（不保存到 flash）

**说明**: 临时修改串口参数（波特率、数据位、停止位、校验位、流控），重启后失效。

**查询命令**:
```
AT+UART_CUR?
```

**设置命令**:
```
AT+UART_CUR=<baudrate>,<databits>,<stopbits>,<parity>,<flow control>
```

**参数说明**:
| 参数 | 说明 |
|------|------|
| `<baudrate>` | 波特率，ESP8266 支持 80 ~ 4500000 |
| `<databits>` | 数据位: 5/6/7/8 |
| `<stopbits>` | 停止位: 1=1bit, 2=1.5bit, 3=2bit |
| `<parity>` | 校验: 0=None, 1=Odd, 2=Even |
| `<flow control>` | 流控: 0=关闭, 1=RTS, 2=CTS, 3=RTS+CTS |

**示例**:
```
AT+UART_CUR=115200,8,1,0,0

OK
```

---

### 1.9 AT+UART_DEF — 设置 UART 默认配置（保存到 flash）

**说明**: 修改串口参数并保存到 flash，重启后仍然有效。

**查询命令**:
```
AT+UART_DEF?
```

**设置命令**:
```
AT+UART_DEF=<baudrate>,<databits>,<stopbits>,<parity>,<flow control>
```

**参数说明**: 同 AT+UART_CUR

**示例**:
```
AT+UART_DEF=115200,8,1,0,0

OK
```

---

### 1.10 AT+SLEEP — 设置睡眠模式

**说明**: 配置 ESP8266 的睡眠模式。

**查询命令**:
```
AT+SLEEP?
```

**设置命令**:
```
AT+SLEEP=<sleep mode>
```

**参数说明**:
| 值 | 模式 |
|----|------|
| 0 | 禁用睡眠模式 |
| 1 | Modem-sleep DTIM 模式 |
| 2 | Light-sleep 模式 |
| 3 | Modem-sleep listen interval 模式 |

**示例**:
```
AT+SLEEP=0

OK
```

---

### 1.11 AT+SYSRAM? — 查询剩余堆空间

**说明**: 查询当前剩余堆空间和最小堆空间大小（单位字节）。

**命令**:
```
AT+SYSRAM?
```

**响应**:
```
+SYSRAM:<remaining RAM size>,<minimum heap size>
OK
```

**示例**:
```
AT+SYSRAM?

+SYSRAM:148408,84044
OK
```

---

### 1.12 AT+SYSMSG — 查询/设置系统提示信息

**说明**: 控制连接/断开等事件是否输出提示信息。

**查询命令**:
```
AT+SYSMSG?
```

**设置命令**:
```
AT+SYSMSG=<state>
```

**参数说明**:
- Bit0: 退出透传时是否打印 `+QUITT`
- Bit1: 连接时提示信息类型（0=简单版, 1=详细版）
- Bit2: 连接状态提示（Wi-Fi/socket/BLE 状态变化）

**示例**:
```
AT+SYSMSG=2

OK
```

---

### 1.13 AT+USERRAM — 操作用户空闲 RAM

**说明**: 分配/读写/释放用户的空闲 RAM 空间。

**命令**:
```
AT+USERRAM=<operation>,<size>[,<offset>]
```

**参数**:
| 操作 | 说明 |
|------|------|
| 0 | 释放用户 RAM 空间 |
| 1 | 分配用户 RAM 空间 |
| 2 | 写入数据 |
| 3 | 读取数据 |
| 4 | 清除数据 |

**示例**:
```
// 分配 1KB RAM
AT+USERRAM=1,1024

// 写入 500 字节
AT+USERRAM=2,500

// 从偏移 100 处读 64 字节
AT+USERRAM=3,64,100

// 释放 RAM
AT+USERRAM=0
```

---

### 1.14 AT+SYSFLASH — 查询或读写 flash 用户分区

**说明**: 读、写、擦除 flash 中的自定义用户分区（需烧录 `at_customize.bin`）。

**查询命令**:
```
AT+SYSFLASH?
```

**设置命令**:
```
AT+SYSFLASH=<operation>,<partition>,<offset>,<length>
```

**参数**:
| 操作 | 说明 |
|------|------|
| 0 | 擦除分区 |
| 1 | 写分区 |
| 2 | 读分区 |

**示例**:
```
// 读取 100 字节
AT+SYSFLASH=2,"ble_data",0,100

// 写入 10 字节
AT+SYSFLASH=1,"ble_data",100,10

// 擦除 8192 字节
AT+SYSFLASH=0,"ble_data",4096,8192
```

---

### 1.15 AT+RFPOWER — 查询/设置 RF TX Power

**说明**: 设置 Wi-Fi 射频发射功率。ESP8266 取值范围 [40,82]，单位 0.25dBm。

**查询命令**:
```
AT+RFPOWER?
```

**设置命令**:
```
AT+RFPOWER=<wifi_power>
```

**ESP8266 功率等级对照**:
| 设定值 | 实际值 | 功率 |
|--------|--------|------|
| [40,47] | 32 | 8 dBm |
| [48,55] | 48 | 12 dBm |
| [56,63] | 56 | 14 dBm |
| [64,67] | 64 | 16 dBm |
| [68,73] | 68 | 17 dBm |
| [74,77] | 74 | 18.5 dBm |
| [78,81] | 78 | 19.5 dBm |
| 82 | 82 | 20.5 dBm |

**示例**:
```
AT+RFPOWER=78

OK
```

---

### 1.16 AT+SYSROLLBACK — 回滚固件

**说明**: 回滚到另一个 OTA 分区的固件版本。

**命令**:
```
AT+SYSROLLBACK
```

**响应**:
```
OK
```

---

### 1.17 AT+SYSTIMESTAMP — 查询/设置本地时间戳

**说明**: 查询或设置 Unix 时间戳（秒），配合 SNTP 使用。

**查询命令**:
```
AT+SYSTIMESTAMP?
```

**设置命令**:
```
AT+SYSTIMESTAMP=<Unix_timestamp>
```

**示例**:
```
AT+SYSTIMESTAMP=1565853509
// 2019-08-15 15:18:29
OK
```

---

### 1.18 AT+SYSLOG — 启用或禁用 AT 错误代码提示

**说明**: 开启后命令失败时会输出 `ERR CODE:0x%08x` 详细错误码。

**查询命令**:
```
AT+SYSLOG?
```

**设置命令**:
```
AT+SYSLOG=<status>
```

**参数**: 0=禁用, 1=启用

**示例**:
```
AT+SYSLOG=1

OK

AT+FAKE

ERR CODE:0x01090000
ERROR
```

---

### 1.19 AT+SLEEPWKCFG — 设置 Light-sleep 唤醒源

**说明**: 配置 Light-sleep 的唤醒方式。ESP8266 的 GPIO16 不能作为唤醒引脚。

**命令**:
```
AT+SLEEPWKCFG=<wakeup source>,<param1>[,<param2>]
```

**参数**:
| 唤醒源 | 说明 |
|--------|------|
| 0 | 定时器唤醒，param1=睡眠时间(ms) |
| 2 | GPIO 唤醒，param1=GPIO引脚, param2=电平(0低/1高) |

**示例**:
```
// 定时器唤醒，1秒
AT+SLEEPWKCFG=0,1000

// GPIO12 低电平唤醒
AT+SLEEPWKCFG=2,12,0
```

---

### 1.20 AT+SYSSTORE — 设置参数存储模式

**说明**: 控制后续设置命令的配置是否保存到 flash。

**查询命令**:
```
AT+SYSSTORE?
```

**设置命令**:
```
AT+SYSSTORE=<store_mode>
```

**参数**: 0=不存入flash, 1=存入flash(默认)

**示例**:
```
AT+SYSSTORE=0
AT+CWMODE=1          // 不保存
AT+SYSSTORE=1
AT+CWMODE=3          // 保存到 flash
```

---

### 1.21 AT+SYSREG — 读写寄存器

**说明**: 直接读写芯片内部寄存器地址。

**命令**:
```
AT+SYSREG=<direct>,<address>[,<write value>]
```

**参数**: direct=0读, 1写

**示例**:
```
// 读寄存器
AT+SYSREG=0,0x3F40402C

// 写寄存器
AT+SYSREG=1,0x3F404010,0x2
```

---

## 2. Wi-Fi AT 命令

### 2.1 AT+CWMODE — 查询/设置 Wi-Fi 模式

**说明**: 设置 ESP8266 的工作模式：Station、SoftAP 或 Station+SoftAP。

**查询命令**:
```
AT+CWMODE?
```

**设置命令**:
```
AT+CWMODE=<mode>[,<auto_connect>]
```

**参数**:
| mode | 模式 |
|------|------|
| 0 | 无 Wi-Fi 模式，关闭 RF |
| 1 | Station 模式 |
| 2 | SoftAP 模式 |
| 3 | SoftAP+Station 模式 |

**示例**:
```
AT+CWMODE=1

OK
```

---

### 2.2 AT+CWJAP — 连接 AP

**说明**: 连接指定 SSID 的 Wi-Fi 热点。ESP8266 作为 Station 连接路由器。

**查询命令**:
```
AT+CWJAP?
```

**设置命令**:
```
AT+CWJAP=<ssid>,<pwd>[,<bssid>][,<pci_en>][,<reconn_interval>][,<listen_interval>][,<scan_mode>][,<jap_timeout>][,<pmf>]
```

**响应**:
```
WIFI CONNECTED
WIFI GOT IP
OK
```

**示例**:
```
// 基本连接
AT+CWJAP="WiFi_SSID","password"

WIFI CONNECTED
WIFI GOT IP
OK

// 指定 BSSID 连接（多个 AP 同名时）
AT+CWJAP="abc","0123456789","ca:d7:19:d8:a6:44"
```

---

### 2.3 AT+CWRECONNCFG — 查询/设置 Wi-Fi 重连配置

**说明**: 配置 Wi-Fi 断开后的自动重连间隔和次数。

**查询命令**:
```
AT+CWRECONNCFG?
```

**设置命令**:
```
AT+CWRECONNCFG=<interval_second>,<repeat_count>
```

**参数**: interval=重连间隔(秒, 0~7200), repeat=重连次数(0~1000, 0=始终重连)

**示例**:
```
AT+CWRECONNCFG=1,100

OK
```

---

### 2.4 AT+CWLAPOPT — 设置扫描结果属性

**说明**: 配置 `AT+CWLAP` 命令扫描结果的显示内容和过滤条件。

**命令**:
```
AT+CWLAPOPT=<reserved>,<print mask>[,<rssi filter>][,<authmode mask>]
```

**示例**:
```
// 显示加密、SSID、RSSI、MAC、信道
AT+CWLAPOPT=1,31

// 只显示 OPEN 方式的 AP
AT+CWLAPOPT=1,31,-100,1
```

---

### 2.5 AT+CWLAP — 扫描可用 AP

**说明**: 扫描周围 Wi-Fi 热点。

**执行命令**:
```
AT+CWLAP
```

**示例**:
```
AT+CWLAP

+CWLAP:3,"WiFi_SSID",-45,"ca:d7:19:d8:a6:44",6,0,0,4,4,7,0
OK
```

---

### 2.6 AT+CWQAP — 断开与 AP 的连接

**说明**: 断开 ESP8266 Station 当前连接的 AP。

**命令**:
```
AT+CWQAP
```

**响应**:
```
OK
```

**示例**:
```
AT+CWQAP

OK
```

---

### 2.7 AT+CWSAP — 配置 SoftAP 参数

**说明**: 配置 ESP8266 SoftAP 模式的 SSID、密码、信道、加密方式等。

**查询命令**:
```
AT+CWSAP?
```

**设置命令**:
```
AT+CWSAP=<ssid>,<pwd>,<chl>,<ecn>[,<max conn>][,<ssid hidden>]
```

**参数**:
| ecn | 加密方式 |
|-----|----------|
| 0 | OPEN |
| 2 | WPA_PSK |
| 3 | WPA2_PSK |
| 4 | WPA_WPA2_PSK |

**示例**:
```
AT+CWSAP="ESP_SoftAP","1234567890",5,3

OK
```

---

### 2.8 AT+CWLIF — 查询 SoftAP 连接的 Station 信息

**说明**: 查询连接到 ESP8266 SoftAP 的客户端 IP 和 MAC。

**命令**:
```
AT+CWLIF
```

**响应**:
```
+CWLIF:<ip addr>,<mac>
OK
```

**示例**:
```
AT+CWLIF

+CWLIF:"192.168.4.2","a4:cf:12:34:56:78"
OK
```

---

### 2.9 AT+CWQIF — 断开 Station 与 SoftAP 的连接

**说明**: 断开指定或所有连接到 SoftAP 的客户端。

**执行命令** (断开所有):
```
AT+CWQIF
```

**设置命令** (断开指定 MAC):
```
AT+CWQIF=<mac>
```

---

### 2.10 AT+CWDHCP — 启用/禁用 DHCP

**说明**: 控制 Station 和 SoftAP 的 DHCP 客户端/服务器。

**查询命令**:
```
AT+CWDHCP?
```

**设置命令**:
```
AT+CWDHCP=<operate>,<mode>
```

**参数**: operate=0禁用/1启用, mode=Bit0(Station)/Bit1(SoftAP)

**示例**:
```
// 启用 Station DHCP
AT+CWDHCP=1,1

// 禁用 SoftAP DHCP
AT+CWDHCP=0,2
```

---

### 2.11 AT+CWDHCPS — 设置 SoftAP DHCP 分配的 IP 范围

**说明**: 配置 SoftAP 模式下 DHCP 服务器分配的 IP 地址池。

**查询命令**:
```
AT+CWDHCPS?
```

**设置命令**:
```
AT+CWDHCPS=<enable>,<lease time>,<start IP>,<end IP>
```

**示例**:
```
AT+CWDHCPS=1,3,"192.168.4.10","192.168.4.15"

OK
```

---

### 2.12 AT+CWAUTOCONN — 设置上电自动连接 AP

**说明**: 配置 ESP8266 上电后是否自动连接之前保存的 AP。

**命令**:
```
AT+CWAUTOCONN=<enable>
```

**示例**:
```
AT+CWAUTOCONN=1

OK
```

---

### 2.13 AT+CWAPPROTO — 查询/设置 SoftAP 的 802.11 协议标准

**说明**: 配置 SoftAP 模式下的 802.11 b/g/n 协议。ESP8266 默认为 802.11bg。

**查询命令**:
```
AT+CWAPPROTO?
```

**设置命令**:
```
AT+CWAPPROTO=<protocol>
```

**参数**: bit0=b, bit1=g, bit2=n

**示例**:
```
// 启用 bgn
AT+CWAPPROTO=7
```

---

### 2.14 AT+CWSTAPROTO — 设置 Station 的 802.11 协议标准

**说明**: 配置 Station 模式下的 802.11 b/g/n 协议。

**查询命令**:
```
AT+CWSTAPROTO?
```

**设置命令**:
```
AT+CWSTAPROTO=<protocol>
```

**示例**:
```
// 启用 bgn
AT+CWSTAPROTO=7
```

---

### 2.15 AT+CIPSTAMAC — 查询/设置 Station MAC 地址

**说明**: 查询或设置 ESP8266 Station 接口的 MAC 地址。

**查询命令**:
```
AT+CIPSTAMAC?
```

**设置命令**:
```
AT+CIPSTAMAC=<mac>
```

**示例**:
```
AT+CIPSTAMAC="1a:fe:35:98:d3:7b"

OK
```

---

### 2.16 AT+CIPAPMAC — 查询/设置 SoftAP MAC 地址

**说明**: 查询或设置 ESP8266 SoftAP 接口的 MAC 地址。

**查询命令**:
```
AT+CIPAPMAC?
```

**设置命令**:
```
AT+CIPAPMAC=<mac>
```

**示例**:
```
AT+CIPAPMAC="18:fe:35:98:d3:7b"

OK
```

---

### 2.17 AT+CIPSTA — 查询/设置 Station IP 地址

**说明**: 设置 ESP8266 Station 接口的静态 IP 地址（需关闭 DHCP）。

**查询命令**:
```
AT+CIPSTA?
```

**设置命令**:
```
AT+CIPSTA=<"ip">[,<"gateway">,<"netmask">]
```

**示例**:
```
AT+CIPSTA="192.168.6.100","192.168.6.1","255.255.255.0"

OK
```

---

### 2.18 AT+CIPAP — 查询/设置 SoftAP IP 地址

**说明**: 设置 ESP8266 SoftAP 接口的静态 IP 地址。

**查询命令**:
```
AT+CIPAP?
```

**设置命令**:
```
AT+CIPAP=<"ip">[,<"gateway">,<"netmask">]
```

**示例**:
```
AT+CIPAP="192.168.5.1","192.168.5.1","255.255.255.0"

OK
```

---

### 2.19 AT+CWSTARTSMART — 开启 SmartConfig

**说明**: 启动 SmartConfig 配网功能（ESP-TOUCH / AirKiss），使用手机 APP 将 Wi-Fi 信息发送给 ESP8266。

**执行命令** (ESP-TOUCH+AirKiss 兼容模式):
```
AT+CWSTARTSMART
```

**设置命令** (指定类型):
```
AT+CWSTARTSMART=<type>[,<auth floor>]
```

**参数**: type=1(ESP-TOUCH), 2(AirKiss), 3(ESP-TOUCH+AirKiss)

**示例**:
```
AT+CWMODE=1
AT+CWSTARTSMART
```

---

### 2.20 AT+CWSTOPSMART — 停止 SmartConfig

**说明**: 停止 SmartConfig 配网，释放内存。

**命令**:
```
AT+CWSTOPSMART
```

**示例**:
```
AT+CWSTOPSMART

OK
```

---

### 2.21 AT+WPS — 设置 WPS 功能

**说明**: 通过 WPS (Wi-Fi Protected Setup) 连接路由器。

**命令**:
```
AT+WPS=<enable>[,<auth floor>]
```

**示例**:
```
AT+CWMODE=1
AT+WPS=1
```

---

### 2.22 AT+MDNS — 设置 mDNS 功能

**说明**: 配置 mDNS 服务，使局域网内可通过主机名发现设备。

**命令**:
```
AT+MDNS=<enable>[,<hostname>,<service_name>,<port>]
```

**示例**:
```
AT+MDNS=1,"espressif","_iot",8080

AT+MDNS=0
```

---

### 2.23 AT+CWHOSTNAME — 查询/设置 Station 主机名

**说明**: 设置 ESP8266 Station 在路由器上显示的主机名。

**查询命令**:
```
AT+CWHOSTNAME?
```

**设置命令**:
```
AT+CWHOSTNAME=<hostname>
```

**示例**:
```
AT+CWHOSTNAME="my_esp8266"

OK
```

---

### 2.24 AT+CWCOUNTRY — 查询/设置 Wi-Fi 国家码

**说明**: 配置 Wi-Fi 国家代码以符合当地无线电法规。

**查询命令**:
```
AT+CWCOUNTRY?
```

**设置命令**:
```
AT+CWCOUNTRY=<country_policy>,<country_code>,<start_channel>,<total_channel_count>
```

**示例**:
```
AT+CWCOUNTRY=1,"CN",1,13

OK
```

---

## 3. TCP/IP AT 命令

### 3.1 AT+CIPV6 — 启用/禁用 IPv6

**说明**: 使能或禁用 IPv6 网络协议栈。

**查询命令**:
```
AT+CIPV6?
```

**设置命令**:
```
AT+CIPV6=<enable>
```

**示例**:
```
AT+CIPV6=1

OK
```

---

### 3.2 AT+CIPSTATUS — 查询连接状态

**说明**: 查询当前 Wi-Fi 状态和 TCP/UDP/SSL 连接信息。

**命令**:
```
AT+CIPSTATUS
```

**响应**:
```
STATUS:<stat>
+CIPSTATUS:<link ID>,<"type">,<"remote IP">,<remote port>,<local port>,<tetype>
OK
```

**状态值**:
| stat | 说明 |
|------|------|
| 0 | 未初始化 |
| 1 | 已初始化，未连接 |
| 2 | 已连接 AP，获得 IP |
| 3 | 已建立 TCP/UDP/SSL |
| 4 | 所有连接已断开 |
| 5 | 开始过连接但未连上 |

**示例**:
```
AT+CIPSTATUS

STATUS:2
OK
```

---

### 3.3 AT+CIPDOMAIN — 域名解析

**说明**: DNS 解析域名得到 IP 地址。

**命令**:
```
AT+CIPDOMAIN=<"domain name">[,<ip network>]
```

**参数**: ip_network=1(首选IPv4), 2(仅IPv4), 3(仅IPv6)

**示例**:
```
AT+CIPDOMAIN="iot.espressif.cn"

+CIPDOMAIN:"192.168.1.100"
OK
```

---

### 3.4 AT+CIPSTART — 建立 TCP/UDP/SSL 连接

**说明**: 建立 TCP 客户端、UDP 或 SSL 连接。

**建立 TCP 连接**:

单连接模式:
```
AT+CIPSTART=<"type">,<"remote host">,<remote port>[,<keep alive>][,<"local IP">]
```

多连接模式:
```
AT+CIPSTART=<link ID>,<"type">,<"remote host">,<remote port>[,<keep alive>][,<"local IP">]
```

**建立 UDP 传输**:

单连接:
```
AT+CIPSTART=<"type">,<"remote host">,<remote port>[,<local port>,<mode>,<"local IP">]
```

**建立 SSL 连接**:
```
AT+CIPSTART=[<link ID>,]<"type">,<"remote host">,<remote port>[,<keep alive>,<"local IP">]
```

**注意**: ESP8266 只能创建一条 SSL 连接，且 SSL 连接需占用大量内存。

**示例**:
```
// TCP 连接
AT+CIPSTART="TCP","192.168.1.100",8080

CONNECT
OK

// TCP 多连接
AT+CIPMUX=1
AT+CIPSTART=0,"TCP","192.168.1.100",8080

// UDP
AT+CIPSTART="UDP","192.168.101.110",1000,1002,2

// SSL
AT+CIPSTART="SSL","iot.espressif.cn",8443
```

---

### 3.5 AT+CIPSTARTEX — 自动分配 ID 的连接

**说明**: 多连接模式下无需手动指定 link ID，系统自动分配。

**命令**: 同 AT+CIPSTART，但多连接下不传 link ID。

---

### 3.6 `+++` — 退出透传模式

**说明**: 在 Wi-Fi 透传模式下退出回到命令模式。

**命令**: 输入 `+++`（无需 CR-LF 结尾）

**注意**: 三个 `+` 字符前后需保持至少 20ms 静默，字符间隔不超过 20ms。

---

### 3.7 AT+CIPSEND — 发送数据

**说明**: 在普通模式或透传模式下发送数据。

**普通模式** (指定长度):
```
AT+CIPSEND=<length>          // 单连接
AT+CIPSEND=<link ID>,<length>  // 多连接
```

**透传模式**:
```
AT+CIPSEND
```

**响应**: `>` 后输入数据，`SEND OK` 表示发送成功。

**示例**:
```
AT+CIPSEND=10

> 1234567890
SEND OK
```

---

### 3.8 AT+CIPSENDEX — 扩展方式发送数据

**说明**: 在普通模式下发送数据，支持使用 `\0`（0x5C 0x30）触发发送。

**命令**:
```
AT+CIPSENDEX=<length>          // 单连接
AT+CIPSENDEX=<link ID>,<length>  // 多连接
```

**示例**:
```
AT+CIPSENDEX=100

> hello\0
SEND OK
```

---

### 3.9 AT+CIPCLOSE — 关闭连接

**说明**: 关闭 TCP/UDP/SSL 连接。

**关闭指定连接** (多连接模式):
```
AT+CIPCLOSE=<link ID>
```

**关闭当前连接** (单连接模式):
```
AT+CIPCLOSE
```

**注意**: link ID=5 表示关闭所有连接。

---

### 3.10 AT+CIFSR — 查询本地 IP 和 MAC 地址

**说明**: 查询 ESP8266 所有接口的 IP 和 MAC 地址。

**命令**:
```
AT+CIFSR
```

**响应**:
```
+CIFSR:APIP,<"APIP">
+CIFSR:APMAC,<"APMAC">
+CIFSR:STAIP,<"STAIP">
+CIFSR:STAMAC,<"STAMAC">
OK
```

**示例**:
```
AT+CIFSR

+CIFSR:APIP,"192.168.4.1"
+CIFSR:APMAC,"5a:cf:12:34:56:78"
+CIFSR:STAIP,"192.168.1.105"
+CIFSR:STAMAC,"5a:cf:12:34:56:79"
OK
```

---

### 3.11 AT+CIPMUX — 启用/禁用多连接模式

**说明**: 设置是否支持多路连接（最多 5 路）。

**查询命令**:
```
AT+CIPMUX?
```

**设置命令**:
```
AT+CIPMUX=<mode>
```

**参数**: 0=单连接, 1=多连接

**示例**:
```
AT+CIPMUX=1

OK
```

---

### 3.12 AT+CIPSERVER — 建立/关闭 TCP 服务器

**说明**: 在多连接模式下创建 TCP 服务器。

**查询命令**:
```
AT+CIPSERVER?
```

**设置命令**:
```
AT+CIPSERVER=<mode>[,<param2>]
```

**参数**: mode=0(关闭服务器), mode=1(创建服务器, port 默认 333)

**注意**: ESP8266 不支持 SSL 服务器。

**示例**:
```
AT+CIPMUX=1
AT+CIPSERVER=1,80

OK
```

---

### 3.13 AT+CIPSERVERMAXCONN — 设置服务器最大连接数

**说明**: 设置服务器允许建立的最大客户端连接数。

**查询命令**:
```
AT+CIPSERVERMAXCONN?
```

**设置命令**:
```
AT+CIPSERVERMAXCONN=<num>
```

**示例**:
```
AT+CIPMUX=1
AT+CIPSERVERMAXCONN=2
AT+CIPSERVER=1,80
```

---

### 3.14 AT+CIPMODE — 查询/设置传输模式

**说明**: 设置为普通模式或透传模式。

**查询命令**:
```
AT+CIPMODE?
```

**设置命令**:
```
AT+CIPMODE=<mode>
```

**参数**: 0=普通模式, 1=透传模式

**示例**:
```
AT+CIPMODE=1

OK
```

---

### 3.15 AT+SAVETRANSLINK — 设置开机透传模式

**说明**: 配置 ESP8266 上电后自动建立 TCP/UDP/SSL 连接并进入透传模式。

**TCP/SSL 透传**:
```
AT+SAVETRANSLINK=<mode>,<"remote host">,<remote port>[,<"type">,<keep alive>]
```

**UDP 透传**:
```
AT+SAVETRANSLINK=<mode>,<"remote host">,<remote port>,[<"type">,<local port>]
```

**示例**:
```
AT+SAVETRANSLINK=1,"192.168.6.110",1002,"TCP"

OK
```

---

### 3.16 AT+CIPSTO — 设置服务器超时时间

**说明**: 配置 TCP/SSL 服务器空闲超时断开时间。

**查询命令**:
```
AT+CIPSTO?
```

**设置命令**:
```
AT+CIPSTO=<time>
```

**参数**: 0~7200 秒，0=永不超时

**示例**:
```
AT+CIPSTO=10

OK
```

---

### 3.17 AT+CIPSNTPCFG — 设置 SNTP 服务器

**说明**: 配置 SNTP 时间同步服务器和时区。

**查询命令**:
```
AT+CIPSNTPCFG?
```

**设置命令**:
```
AT+CIPSNTPCFG=<enable>,<timezone>[,<SNTP server1>,<SNTP server2>,<SNTP server3>]
```

**示例**:
```
AT+CIPSNTPCFG=1,8,"cn.ntp.org.cn","ntp.sjtu.edu.cn"

OK
```

---

### 3.18 AT+CIPSNTPTIME? — 查询 SNTP 时间

**说明**: 查询通过 SNTP 获取的网络时间。

**命令**:
```
AT+CIPSNTPTIME?
```

**响应**:
```
+CIPSNTPTIME:<asctime style time>
OK
```

**示例**:
```
AT+CIPSNTPTIME?

+CIPSNTPTIME:Mon Dec 12 02:33:32 2016
OK
```

---

### 3.19 AT+CIUPDATE — 通过 Wi-Fi 升级固件

**说明**: 通过 OTA 方式升级 ESP8266 AT 固件。

**执行命令** (升级到最新版):
```
AT+CIUPDATE
```

**设置命令** (指定版本):
```
AT+CIUPDATE=<ota mode>[,<version>][,<firmware name>][,<nonblocking>]
```

**示例**:
```
AT+CIUPDATE

+CIPUPDATE:1
+CIPUPDATE:2
+CIPUPDATE:3
+CIPUPDATE:4
OK
```

---

### 3.20 AT+CIPDINFO — 设置 +IPD 消息详情

**说明**: 控制接收数据时是否显示对端 IP 和端口信息。

**命令**:
```
AT+CIPDINFO=<mode>
```

**参数**: 0=不显示, 1=显示

**示例**:
```
AT+CIPDINFO=1

OK
```

---

### 3.21 AT+CIPSSLCCONF — 设置 SSL 客户端配置

**说明**: 配置 SSL 连接的证书认证方式。

**查询命令**:
```
AT+CIPSSLCCONF?
```

**设置命令**:
```
AT+CIPSSLCCONF=<auth_mode>[,<pki_number>][,<ca_number>]
```

**参数**:
| auth_mode | 说明 |
|-----------|------|
| 0 | 不认证 |
| 1 | 提供客户端证书 |
| 2 | 校验证书 |
| 3 | 双向认证 |

**示例**:
```
AT+CIPSSLCCONF=0

OK
```

---

### 3.22 AT+CIPSSLCCN — 查询/设置 SSL 客户端 Common Name

**说明**: 设置 SSL 连接时验证服务器证书的公用名。

**命令**:
```
AT+CIPSSLCCN=<"common name">
```

**示例**:
```
AT+CIPSSLCCN="example.com"
```

---

### 3.23 AT+CIPSSLCSNI — 设置 SSL 客户端 SNI

**说明**: 设置 SSL ClientHello 中的 SNI (Server Name Indication)。

**命令**:
```
AT+CIPSSLCSNI=<"sni">
```

**示例**:
```
AT+CIPSSLCSNI="www.example.com"
```

---

### 3.24 AT+CIPSSLCALPN — 设置 SSL 客户端 ALPN

**说明**: 配置 SSL 连接的应用层协议协商（ALPN）。

**命令**:
```
AT+CIPSSLCALPN=<counts>[,<"alpn">][,<"alpn">][,<"alpn">]
```

**示例**:
```
AT+CIPSSLCALPN=1,"h2"
```

---

### 3.25 AT+CIPSSLCPSK — 设置 SSL 客户端 PSK

**说明**: 配置 SSL 连接的预共享密钥（PSK）。

**命令**:
```
AT+CIPSSLCPSK=<"psk">,<"hint">
```

---

### 3.26 AT+CIPRECONNINTV — 设置透传模式重连间隔

**说明**: 配置 Wi-Fi 透传模式下连接断开后的自动重连间隔。

**查询命令**:
```
AT+CIPRECONNINTV?
```

**设置命令**:
```
AT+CIPRECONNINTV=<interval>
```

**参数**: 单位 100ms，范围 [1,36000]

**示例**:
```
AT+CIPRECONNINTV=10

OK
```

---

### 3.27 AT+CIPRECVMODE — 设置 Socket 接收模式

**说明**: 配置 socket 数据的接收方式。ESP8266 默认接收窗口 5760 字节。

**查询命令**:
```
AT+CIPRECVMODE?
```

**设置命令**:
```
AT+CIPRECVMODE=<mode>
```

**参数**: 0=主动模式(+IPD 推送), 1=被动模式(需主动读取)

**示例**:
```
AT+CIPRECVMODE=1

OK
```

---

### 3.28 AT+CIPRECVDATA — 获取被动接收数据

**说明**: 在被动接收模式下读取缓存的 socket 数据。

**命令**:
```
AT+CIPRECVDATA=[<link_id>,]<len>
```

**示例**:
```
AT+CIPRECVDATA=0,100

+CIPRECVDATA:10,hello
OK
```

---

### 3.29 AT+CIPRECVLEN? — 查询被动接收数据长度

**说明**: 查询被动接收模式下各连接缓存的数据长度。

**命令**:
```
AT+CIPRECVLEN?
```

**响应**:
```
+CIPRECVLEN:<link0_len>,<link1_len>,<link2_len>,<link3_len>,<link4_len>
OK
```

---

### 3.30 AT+PING — Ping 对端主机

**说明**: Ping 测试网络连通性。

**命令**:
```
AT+PING=<"host">
```

**示例**:
```
AT+PING="192.168.1.1"

+PING:10
OK

AT+PING="www.baidu.com"

+PING:15
OK
```

---

### 3.31 AT+CIPDNS — 设置 DNS 服务器

**说明**: 配置手动或自动 DNS 服务器。

**查询命令**:
```
AT+CIPDNS?
```

**设置命令**:
```
AT+CIPDNS=<enable>[,<"DNS IP1">,<"DNS IP2">,<"DNS IP3">]
```

**示例**:
```
AT+CIPDNS=1,"208.67.222.222","114.114.114.114","8.8.8.8"

OK
```

---

### 3.32 AT+CIPTCPOPT — 设置 Socket 选项

**说明**: 配置 socket 的 SO_LINGER、TCP_NODELAY、SO_SNDTIMEO 选项。

**查询命令**:
```
AT+CIPTCPOPT?
```

**设置命令**:
```
AT+CIPTCPOPT=[<so_linger>],[<tcp_nodelay>],[<so_sndtimeo>]
```

**示例**:
```
AT+CIPTCPOPT=0,1,0

OK
```

---

## 4. MQTT AT 命令

### 4.1 AT+MQTTUSERCFG — 设置 MQTT 用户属性

**说明**: 配置 MQTT 客户端 ID、用户名、密码、TLS 方案等。

**命令**:
```
AT+MQTTUSERCFG=<LinkID>,<scheme>,<"client_id">,<"username">,<"password">,<cert_key_ID>,<CA_ID>,<"path">
```

**参数**: LinkID 固定为 0，scheme 见下表

| scheme | 说明 |
|--------|------|
| 1 | MQTT over TCP |
| 6 | MQTT over WebSocket |

**示例**:
```
AT+MQTTUSERCFG=0,1,"esp8266_client","user","pass",0,0,""

OK
```

---

### 4.2 AT+MQTTCLIENTID — 设置 MQTT 客户端 ID

**说明**: 设置更长的 MQTT 客户端 ID（替代 AT+MQTTUSERCFG 中的 client_id）。

**命令**:
```
AT+MQTTCLIENTID=<LinkID>,<"client_id">
```

**示例**:
```
AT+MQTTCLIENTID=0,"esp8266_client_001"
```

---

### 4.3 AT+MQTTUSERNAME — 设置 MQTT 用户名

**说明**: 设置更长的 MQTT 登录用户名。

**命令**:
```
AT+MQTTUSERNAME=<LinkID>,<"username">
```

---

### 4.4 AT+MQTTPASSWORD — 设置 MQTT 密码

**说明**: 设置更长的 MQTT 登录密码。

**命令**:
```
AT+MQTTPASSWORD=<LinkID>,<"password">
```

---

### 4.5 AT+MQTTCONNCFG — 设置 MQTT 连接属性

**说明**: 配置 KeepAlive、Clean Session、遗嘱消息等。

**命令**:
```
AT+MQTTCONNCFG=<LinkID>,<keepalive>,<disable_clean_session>,<"lwt_topic">,<"lwt_msg">,<lwt_qos>,<lwt_retain>
```

**示例**:
```
AT+MQTTCONNCFG=0,120,0,"","",0,0
```

---

### 4.6 AT+MQTTCONN — 连接 MQTT Broker

**说明**: 连接到 MQTT 服务器。

**查询命令**:
```
AT+MQTTCONN?
```

**设置命令**:
```
AT+MQTTCONN=<LinkID>,<"host">,<port>,<reconnect>
```

**示例**:
```
AT+MQTTCONN=0,"broker.emqx.io",1883,1

OK
```

---

### 4.7 AT+MQTTPUB — 发布 MQTT 消息（字符串）

**说明**: 发布字符串格式的 MQTT 消息。

**命令**:
```
AT+MQTTPUB=<LinkID>,<"topic">,<"data">,<qos>,<retain>
```

**示例**:
```
AT+MQTTPUB=0,"/topic/test","hello mqtt",1,0

OK
```

---

### 4.8 AT+MQTTPUBRAW — 发布 MQTT 消息（二进制）

**说明**: 发布二进制格式的 MQTT 消息。ESP8266 默认最大长度受 MQTT_BUFFER_SIZE_BYTE 宏限制（默认 512）。

**命令**:
```
AT+MQTTPUBRAW=<LinkID>,<"topic">,<length>,<qos>,<retain>
```

**示例**:
```
AT+MQTTPUBRAW=0,"/topic/bin",5,1,0

> hello
+MQTTPUB:OK
```

---

### 4.9 AT+MQTTSUB — 订阅 MQTT Topic

**说明**: 订阅一个或多个 MQTT 主题。

**查询命令**:
```
AT+MQTTSUB?
```

**设置命令**:
```
AT+MQTTSUB=<LinkID>,<"topic">,<qos>
```

**示例**:
```
AT+MQTTSUB=0,"/topic/test",1

OK

// 收到消息时:
+MQTTSUBRECV:0,"/topic/test",11,hello world
```

---

### 4.10 AT+MQTTUNSUB — 取消订阅 MQTT Topic

**说明**: 取消订阅指定的 MQTT 主题。

**命令**:
```
AT+MQTTUNSUB=<LinkID>,<"topic">
```

**示例**:
```
AT+MQTTUNSUB=0,"/topic/test"

OK
```

---

### 4.11 AT+MQTTCLEAN — 断开 MQTT 连接

**说明**: 断开 MQTT 连接并释放资源。

**命令**:
```
AT+MQTTCLEAN=<LinkID>
```

**示例**:
```
AT+MQTTCLEAN=0

OK
```

**MQTT 完整使用流程**:
```
AT+MQTTUSERCFG=0,1,"client_id","user","pass",0,0,""
AT+MQTTCONN=0,"broker.emqx.io",1883,1
AT+MQTTSUB=0,"/topic/test",1
AT+MQTTPUB=0,"/topic/test","hello",1,0
AT+MQTTCLEAN=0
```

---

## 5. HTTP AT 命令

### 5.1 AT+HTTPCLIENT — 发送 HTTP 客户端请求

**说明**: 发送 HTTP GET/POST/PUT/DELETE 等请求。

**命令**:
```
AT+HTTPCLIENT=<opt>,<content-type>,<"url">,[<"host">],[<"path">],<transport_type>[,<"data">][,<"http_req_header">][...]
```

**参数**:
| opt | 方法 |
|-----|------|
| 1 | HEAD |
| 2 | GET |
| 3 | POST |
| 4 | PUT |
| 5 | DELETE |

**示例**:
```
// GET 请求
AT+HTTPCLIENT=2,0,"http://httpbin.org/get","httpbin.org","/get",1

+HTTPCLIENT:<size>,<data>
OK

// POST 请求
AT+HTTPCLIENT=3,0,"http://httpbin.org/post","httpbin.org","/post",1,"field1=value1&field2=value2"

+HTTPCLIENT:<size>,<data>
OK
```

---

### 5.2 AT+HTTPGETSIZE — 获取 HTTP 资源大小

**说明**: 获取 HTTP URL 指向的资源文件大小。

**命令**:
```
AT+HTTPGETSIZE=<url>
```

**示例**:
```
AT+HTTPGETSIZE="http://www.baidu.com/img/bdlogo.gif"

+HTTPGETSIZE:12345
OK
```

---

### 5.3 AT+HTTPCPOST — POST 指定长度的 HTTP 数据

**说明**: POST 指定长度的二进制数据到 HTTP 服务器。

**命令**:
```
AT+HTTPCPOST=<url>,<length>[,<http_req_header_cnt>][,<http_req_header>..]
```

**示例**:
```
AT+HTTPCPOST="http://httpbin.org/post",10

OK
>
```

---

## 6. Web Server AT 命令

### 6.1 AT+WEBSERVER — 启用/禁用 Web Server

**说明**: 启用 Web 服务器，可通过浏览器或微信小程序进行 Wi-Fi 配网和 OTA 升级。

**命令**:
```
AT+WEBSERVER=<enable>,<server_port>,<connection_timeout>
```

**示例**:
```
AT+CWMODE=3
AT+CWSAP="ESP_AP","password",11,3,3
AT+CIPMUX=1
AT+WEBSERVER=1,80,25

OK

// 关闭
AT+WEBSERVER=0
```

---

## 7. ESP8266 专用信令测试命令

### 7.1 AT+FACTPLCP — 发送长/短 PLCP

**说明**: ESP8266 Only。配置发送长 PLCP 或短 PLCP 信号。

**命令**:
```
AT+FACTPLCP=<enable>,<tx_with_long>
```

**示例**:
```
AT+FACTPLCP=0,0

OK
```

---

## 8. AT 消息报告

ESP-AT 会主动上报以下系统消息：

| 消息 | 说明 |
|------|------|
| `ready` | AT 固件准备就绪 |
| `busy p...` | 系统忙，请等待 |
| `ERR CODE:<0x%08x>` | 错误代码 |
| `WIFI CONNECTED` | Wi-Fi 已连接 AP |
| `WIFI GOT IP` | 已获取 IP 地址 |
| `WIFI DISCONNECT` | Wi-Fi 已断开 |
| `<link_id>,CONNECT` | TCP/UDP/SSL 连接已建立 |
| `<link_id>,CLOSED` | 连接已关闭 |
| `+IPD,<len>` | 收到网络数据(主动模式) |
| `+IPD,<link_id>,<len>` | 收到网络数据(多连接) |
| `+MQTTCONNECTED` | MQTT 已连接 Broker |
| `+MQTTDISCONNECTED` | MQTT 已断开 |
| `+MQTTSUBRECV:<LinkID>,<"topic">,<len>,<data>` | 收到 MQTT 消息 |
| `SEND OK` | 数据发送成功 |
| `SEND FAIL` | 数据发送失败 |
| `+QUITT` | 退出透传模式 |
| `>` | 等待输入数据 |

---

## 附录: ESP8266 注意事项

1. **AT 命令默认波特率**: 115200, 8, 1, None
2. **每条 AT 命令长度**: 不超过 256 字节
3. **命令以 `\r\n` (CR-LF) 结尾**
4. **SSL 连接**: ESP8266 只能创建一条 SSL 连接，且需要大量内存
5. **SSL 服务器**: ESP8266 不支持 SSL 服务器模式
6. **Deep-sleep**: ESP8266 最大约 3 小时，需 GPIO16 连接 RST
7. **UART 波特率**: 支持 80 ~ 4500000
8. **PHY 模式**: ESP8266 默认 802.11bg，可通过 AT+CWSTAPROTO 切换
9. **RF Power**: 范围 [40,82]，单位 0.25dBm，最大 20.5dBm
10. **MQTT 二进制数据**: ESP8266 默认最大 512 字节（受 MQTT_BUFFER_SIZE_BYTE 限制）
11. **透传模式**: 每次最大接收 2048 字节，最大发送 1460 字节
12. **被动接收缓冲区**: 默认 5760 字节
