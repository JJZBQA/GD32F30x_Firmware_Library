# BMP280 驱动库使用说明

[Bosch 官方驱动 v2.0.3](https://github.com/boschsensortec/BMP280_driver) | BSD-3-Clause

## 目录

- [目录](#目录)
- [概述](#概述)
- [架构设计](#架构设计)
- [快速移植](#快速移植)
- [API 参考](#api-参考)
- [工作模式与预设](#工作模式与预设)
- [补偿算法选择](#补偿算法选择)
- [完整示例](#完整示例)
- [寄存器映射](#寄存器映射)
- [错误码](#错误码)

## 概述

本驱动通过函数指针抽象总线通信层，支持 I2C 和 SPI，无需修改驱动源码即可移植到任意 MCU 平台。

**主要特性**

| 特性 | 说明 |
|------|------|
| 通信接口 | I2C / SPI（3线/4线），通过函数指针注入 |
| 温度补偿 | int32 / double 两种输出 |
| 压力补偿 | int32 / int64 / double 三种输出，宏切换 |
| 电源模式 | Sleep / Forced / Normal |
| IIR 滤波器 | 系数 x0 / x2 / x4 / x8 / x16 |
| 测量预设 | 5 种工作模式（超低功耗 ~ 超高分辨率） |

## 架构设计

```mermaid
flowchart LR
    subgraph Application ["用户应用层"]
        APP[main.c / 业务逻辑]
    end

    subgraph API ["BMP280 驱动 API"]
        INIT[bmp280_init]
        READ_TEMP[bmp280_read_pressure_temperature]
        CONF[bmp280_set_work_mode / set_filter / set_standby_durn]
        COMP[bmp280_compensate_T_int32 / P_int32 / P_int64 / P_double]
    end

    subgraph HAL ["平台适配层（用户实现）"]
        BUS_READ["bus_read(dev_addr, reg_addr, *data, len)"]
        BUS_WRITE["bus_write(dev_addr, reg_addr, *data, len)"]
        DELAY["delay_msec(ms)"]
    end

    subgraph HARDWARE ["硬件"]
        I2C["I2C 外设"]
        SPI["SPI 外设"]
        SENSOR["BMP280 传感器"]
    end

    APP --> INIT
    APP --> READ_TEMP
    APP --> CONF
    APP --> COMP

    INIT -.-> BUS_READ
    INIT -.-> BUS_WRITE
    READ_TEMP -.-> BUS_READ
    READ_TEMP -.-> DELAY
    CONF -.-> BUS_READ
    CONF -.-> BUS_WRITE

    BUS_READ --> I2C
    BUS_READ --> SPI
    BUS_WRITE --> I2C
    BUS_WRITE --> SPI
    I2C --> SENSOR
    SPI --> SENSOR
```

**数据结构关系**

```mermaid
classDiagram
    class bmp280_t {
        +bmp280_calib_param_t calib_param
        +u8 chip_id
        +u8 dev_addr
        +u8 oversamp_temperature
        +u8 oversamp_pressure
        +bus_write *bus_write
        +bus_read *bus_read
        +delay_msec *delay_msec
    }

    class bmp280_calib_param_t {
        +u16 dig_T1
        +s16 dig_T2
        +s16 dig_T3
        +u16 dig_P1 .. dig_P9
        +s32 t_fine
    }

    bmp280_t *-- bmp280_calib_param_t
```

**测量流程**

```mermaid
sequenceDiagram
    participant User as 用户代码
    participant Init as bmp280_init
    participant Read as bmp280_read_pressure_temperature
    participant Bus as bus_read/write
    participant Sensor as BMP280

    User->>Init: 填充 bmp280_t (地址 + 函数指针)
    Init->>Bus: 读 CHIP_ID (0xD0)
    Bus->>Sensor: I2C/SPI 通信
    Sensor-->>Bus: 0x58
    Bus-->>Init: chip_id = 0x58
    Init->>Bus: 读校准参数 (0x88~0x9F)
    Bus-->>Init: dig_T1..dig_P9
    Init-->>User: SUCCESS

    User->>Read: &pressure, &temperature
    Read->>Bus: 读 6 字节 (0xF7~0xFC)
    Bus-->>Read: 原始压力 + 温度数据
    Read->>Read: 补偿计算 int32
    Read-->>User: pressure(Pa), temperature(0.01°C)
```

## 快速移植

### 步骤 1：实现 I/O 函数

```c
// I2C 写：dev_addr=7位地址左移1位，reg_addr=寄存器地址
s8 my_i2c_write(u8 dev_addr, u8 reg_addr, u8 *data, u8 len)
{
    // 调用 MCU 的 I2C 发送接口
    // 例如 HAL_I2C_Mem_Write(&hi2c1, dev_addr, reg_addr,
    //                        I2C_MEMADD_SIZE_8BIT, data, len, 100);
    return 0;
}

// I2C 读
s8 my_i2c_read(u8 dev_addr, u8 reg_addr, u8 *data, u8 len)
{
    // HAL_I2C_Mem_Read(&hi2c1, dev_addr, reg_addr,
    //                   I2C_MEMADD_SIZE_8BIT, data, len, 100);
    return 0;
}

// 毫秒延时
void my_delay(u16 ms)
{
    // HAL_Delay(ms);
}
```

### 步骤 2：初始化驱动

```c
#include "bmp280.h"

struct bmp280_t bmp280;

void bmp280_init_example(void)
{
    bmp280.dev_addr              = BMP280_I2C_ADDRESS1;  // 0x76
    bmp280.bus_write             = my_i2c_write;
    bmp280.bus_read              = my_i2c_read;
    bmp280.delay_msec            = my_delay;
    bmp280.oversamp_temperature  = BMP280_OVERSAMP_2X;
    bmp280.oversamp_pressure     = BMP280_OVERSAMP_16X;

    s8 ret = bmp280_init(&bmp280);
    if (ret == SUCCESS) {
        // chip_id 应为 0x58
    }
}
```

## API 参考

### 初始化

```c
s8 bmp280_init(struct bmp280_t *bmp280);
```

读取 CHIP_ID（`0xD0` 寄存器，期望值 `0x58`）和全部 24 字节校准系数。

### 读取原始数据

| 函数 | 读取寄存器 |
|------|-----------|
| `bmp280_read_uncomp_temperature(s32 *ut)` | 0xFA / 0xFB / 0xFC |
| `bmp280_read_uncomp_pressure(s32 *up)` | 0xF7 / 0xF8 / 0xF9 |
| `bmp280_read_uncomp_pressure_temperature(s32 *up, s32 *ut)` | 一次突发读 6 字节 |

### 温度补偿

```c
s32    bmp280_compensate_T_int32(s32 ut);   // 返回 0.01°C, 如 5123 = 51.23°C
double bmp280_compensate_T_double(s32 ut);  // 返回 °C, 需 #define BMP280_ENABLE_FLOAT
```

### 压力补偿

| 函数 | 精度 | 需要宏定义 |
|------|------|-----------|
| `u32 bmp280_compensate_P_int32(s32 up)` | ~1 Pa RMS 噪声 | - |
| `u64 bmp280_compensate_P_int64(s32 up)` | 高精度 Q24.8 | `BMP280_ENABLE_INT64` + 64 位硬件支持 |
| `double bmp280_compensate_P_double(s32 up)` | 浮点精度 | `BMP280_ENABLE_FLOAT` |

返回单位：**Pa**，如 `96386` = 963.86 hPa。

### 一次读取补偿后数据

```c
s8 bmp280_read_pressure_temperature(u32 *pressure, s32 *temperature);
// 内部调用 read_uncomp + compensate_T_int32 + compensate_P_int32
```

### 配置

```c
// 过采样
s8 bmp280_set_oversamp_temperature(u8 value);   // 0=跳过, 1..5 = 1x~16x
s8 bmp280_set_oversamp_pressure(u8 value);
s8 bmp280_get_oversamp_temperature(u8 *value);
s8 bmp280_get_oversamp_pressure(u8 *value);

// 电源模式
s8 bmp280_set_power_mode(u8 mode);   // SLEEP=0, FORCED=1, NORMAL=3
s8 bmp280_get_power_mode(u8 *mode);

// IIR 滤波器
s8 bmp280_set_filter(u8 coeff);      // OFF=0, 2=1, 4=2, 8=3, 16=4
s8 bmp280_get_filter(u8 *coeff);

// Normal 模式待机时间
s8 bmp280_set_standby_durn(u8 dur);  // 1ms~4000ms
s8 bmp280_get_standby_durn(u8 *dur);

// SPI 3 线模式
s8 bmp280_set_spi3(u8 enable);
s8 bmp280_get_spi3(u8 *enable);

// 软复位 (写 0xB6 到 0xE0)
s8 bmp280_set_soft_rst(void);
```

### 高级单次测量（Forced 模式）

```c
s8 bmp280_get_forced_uncomp_pressure_temperature(s32 *up, s32 *ut);
// 自动写 Forced 模式 -> 等待转换完成 -> 读取原始数据
// 依赖 bmp280_compute_wait_time 和 delay_msec
```

### 通用寄存器读写

```c
s8 bmp280_write_register(u8 addr, u8 *data, u8 len);
s8 bmp280_read_register(u8 addr, u8 *data, u8 len);
```

## 工作模式与预设

### 预设工作模式

```c
s8 bmp280_set_work_mode(u8 mode);
```

| 宏 | 值 | 压力过采 | 温度过采 | 适用场景 |
|----|----|---------|---------|---------|
| `BMP280_ULTRA_LOW_POWER_MODE` | 0 | 1x | 1x | 电池供电、低功耗 |
| `BMP280_LOW_POWER_MODE` | 1 | 2x | 1x | 手持设备动态模式 |
| `BMP280_STANDARD_RESOLUTION_MODE` | 2 | 4x | 1x | 常规精度 |
| `BMP280_HIGH_RESOLUTION_MODE` | 3 | 8x | 1x | 高精度静态测量 |
| `BMP280_ULTRA_HIGH_RESOLUTION_MODE` | 4 | 16x | 2x | 最高精度（含滤波） |

### 电源模式

```mermaid
stateDiagram-v2
    SLEEP --> FORCED : 写 0x01/0x02
    SLEEP --> NORMAL : 写 0x03
    FORCED --> SLEEP : 自动（测量完成）
    NORMAL --> SLEEP : 写 0x00
    NORMAL --> NORMAL : 循环：测量 ↔ 待机
```

### IIR 滤波器

```c
bmp280_set_filter(BMP280_FILTER_COEFF_OFF);  // 无滤波
bmp280_set_filter(BMP280_FILTER_COEFF_2);    // 系数 2
bmp280_set_filter(BMP280_FILTER_COEFF_4);    // 系数 4
bmp280_set_filter(BMP280_FILTER_COEFF_8);    // 系数 8
bmp280_set_filter(BMP280_FILTER_COEFF_16);   // 系数 16
```

滤波器仅在 **Normal 模式**下生效。

## 补偿算法选择

驱动的三个开关宏（默认全部开启）：

```c
#define BMP280_ENABLE_FLOAT   // 启用 double 补偿函数
#define BMP280_ENABLE_INT64   // 启用 int64 压力补偿
```

| 组合 | 温度输出 | 压力输出 | 适用平台 |
|------|---------|---------|---------|
| 默认（无额外宏） | `_int32` (0.01°C) | `_int32` (Pa) | 所有 MCU |
| 开启 `BMP280_ENABLE_INT64` | `_int32` | `_int32` + `_int64` (Q24.8) | Cortex-M3/M4/M7 |
| 开启 `BMP280_ENABLE_FLOAT` | `_int32` + `_double` | `_int32` + `_double` | 带 FPU 的 MCU |
| 全部开启 | 全部三种 | 全部三种 | Cortex-M4F/M7 |

> GD32F303 带有单精度 FPU，虽然 `double` 用软浮点，性能仍可接受。建议同时开启 `BMP280_ENABLE_INT64` 以获得最佳压力精度。

## 完整示例

### I2C Forced 模式单次测量

```c
#include "bmp280.h"

static struct bmp280_t bmp280;

// 需要用户实现的 I/O 函数声明
extern s8 my_i2c_write(u8 dev_addr, u8 reg_addr, u8 *data, u8 len);
extern s8 my_i2c_read(u8 dev_addr, u8 reg_addr, u8 *data, u8 len);
extern void my_delay(u16 ms);

int main(void)
{
    /* 1. 配置结构体 */
    bmp280.dev_id   = BMP280_I2C_ADDRESS1;   // SDO=GND → 0x76
    bmp280.bus_write = my_i2c_write;
    bmp280.bus_read  = my_i2c_read;
    bmp280.delay_msec = my_delay;
    bmp280.oversamp_temperature = BMP280_OVERSAMP_2X;
    bmp280.oversamp_pressure    = BMP280_OVERSAMP_16X;

    /* 2. 初始化（读取 ID + 校准数据） */
    if (bmp280_init(&bmp280) != SUCCESS) {
        while (1);  // 初始化失败
    }

    if (bmp280.chip_id != 0x58) {
        while (1);  // 芯片 ID 不匹配
    }

    /* 3. 每 5 秒测量一次（Forced 模式） */
    while (1) {
        u32 pressure;
        s32 temperature;

        bmp280_read_pressure_temperature(&pressure, &temperature);

        // temperature: 5123 = 51.23°C
        // pressure: 96386 = 963.86 hPa
        my_delay(5000);
    }
}
```

### Normal 模式连续采样

```c
#include "bmp280.h"

void bmp280_normal_mode_example(void)
{
    /* 配置为 Normal 模式，超高分辨率 */
    bmp280_set_oversamp_temperature(BMP280_OVERSAMP_2X);
    bmp280_set_oversamp_pressure(BMP280_OVERSAMP_16X);
    bmp280_set_filter(BMP280_FILTER_COEFF_16);
    bmp280_set_standby_durn(BMP280_STANDBY_TIME_125_MS);
    bmp280_set_power_mode(BMP280_NORMAL_MODE);  // 持续测量

    /* 读取 */
    u32 pressure;
    s32 temperature;
    bmp280_read_pressure_temperature(&pressure, &temperature);
}
```

### 单次 Forced 模式（用封装函数）

```c
void bmp280_forced_shot(void)
{
    s32 up, ut;

    // 此函数自动：设置 oversampling → 写 Forced 模式 → 等转换 → 读原始数据
    bmp280_get_forced_uncomp_pressure_temperature(&up, &ut);

    s32 temp = bmp280_compensate_T_int32(ut);
    u32 pres = bmp280_compensate_P_int32(up);

    // temp: 0.01°C, pres: Pa
}
```

## 寄存器映射

```mermaid
xychart-beta
    title "BMP280 寄存器地址分布"
    x-axis ["校准 (0x88-0x9F)", "ID (0xD0)", "复位 (0xE0)", "状态 (0xF3)", "控制 (0xF4)", "配置 (0xF5)", "数据 (0xF7-0xFC)"]
    y-axis "地址" 0x80 --> 0xFC
```

| 地址 | 寄存器名 | 用途 | 长度 |
|------|---------|------|------|
| 0x88~0x89 | dig_T1 | 温度校准 1 | 2B |
| 0x8A~0x8B | dig_T2 | 温度校准 2 | 2B |
| 0x8C~0x8D | dig_T3 | 温度校准 3 | 2B |
| 0x8E~0x9F | dig_P1~P9 | 压力校准 (x9) | 18B |
| 0xD0 | chip_id | 芯片 ID = 0x58 | 1B |
| 0xE0 | reset | 软复位（写 0xB6） | 1B |
| 0xF3 | status | 状态（measuring / im_update） | 1B |
| 0xF4 | ctrl_meas | 过采样 + 电源模式 | 1B |
| 0xF5 | config | 待机时间 + 滤波器 + SPI | 1B |
| 0xF7 | press_msb | 压力高字节 | 1B |
| 0xF8 | press_lsb | 压力中字节 | 1B |
| 0xF9 | press_xlsb | 压力低字节 (4bit) | 1B |
| 0xFA | temp_msb | 温度高字节 | 1B |
| 0xFB | temp_lsb | 温度中字节 | 1B |
| 0xFC | temp_xlsb | 温度低字节 (4bit) | 1B |

## 错误码

| 宏 | 值 | 说明 |
|----|----|------|
| `SUCCESS` | 0 | 操作成功 |
| `ERROR` / `E_BMP280_COMM_RES` | -1 | 通信错误（I2C/SPI 失败） |
| `E_BMP280_OUT_OF_RANGE` | -2 | 参数超出范围 |
| `E_BMP280_NULL_PTR` | -127 | `p_bmp280` 空指针（未 init） |
