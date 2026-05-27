# BMI323 六轴惯性传感器 API 解析文档

> Bosch Sensortec BMI3XY SensorAPI v2.4.0 — 中文解析

---

## 目录

1. [BMI323 概述](#1-bmi323-概述)
2. [软件架构](#2-软件架构)
3. [API 函数清单](#3-api-函数清单)
4. [核心数据结构](#4-核心数据结构)
5. [API 使用流程](#5-api-使用流程)
6. [示例程序说明](#6-示例程序说明)
7. [附录：寄存器映射](#7-附录寄存器映射)

---

## 1. BMI323 概述

BMI323 是 Bosch Sensortec 推出的低功耗 6 轴惯性测量单元 (IMU)，包含：

- **16 位三轴加速度计** (±2/±4/±8/±16g)
- **16 位三轴陀螺仪** (±125/±250/±500/±1000/±2000°/s)
- **16 位数字温度传感器**
- **2KB FIFO** 缓冲区
- 接口：SPI (10MHz)、I2C (1MHz)、I3C

### 特性概要

```mermaid
mindmap
  root((BMI323))
    加速度计
      ±2g / ±4g / ±8g / ±16g
      噪声 180µg/√Hz
      ODR 6.25Hz ~ 1.6kHz
    陀螺仪
      ±125°/s ~ ±2000°/s
      噪声 0.007°/s/√Hz
      ODR 6.25Hz ~ 6.4kHz
    内置功能
      计步器 / 计步检测
      任意运动 / 静止检测
      倾斜 / 翻转 / 方向检测
      单/双/三次敲击检测
      显著运动检测
    接口
      SPI / I2C / I3C
      2KB FIFO
      中断 INT1 / INT2
```

---

## 2. 软件架构

### 2.1 文件结构

```
Source/
├── bmi3.h          # BMI3 通用 API（初始化、寄存器读写）
├── bmi3.c          # BMI3 通用 API 实现
├── bmi3_defs.h     # BMI3 通用数据结构与宏定义
├── bmi323.h        # BMI323 专用 API（传感器配置、功能控制）
├── bmi323.c        # BMI323 专用 API 实现
└── bmi323_defs.h   # BMI323 专用宏定义与函数指针类型
```

### 2.2 分层架构

```mermaid
graph TB
    subgraph 用户应用层
        APP[用户应用程序]
    end

    subgraph 传感器API层
        BMI3[bmi3.c/h<br/>通用接口层]
        BMI323[bmi323.c/h<br/>BMI323专用层]
        COMMON[common.c/h<br/>平台抽象层]
    end

    subgraph 硬件抽象层
        READ[bmi323_read_fptr_t<br/>读函数指针]
        WRITE[bmi323_write_fptr_t<br/>写函数指针]
        DELAY[bmi323_delay_us_fptr_t<br/>延时函数指针]
    end

    subgraph 硬件层
        SPI[SPI 接口]
        I2C[I2C 接口]
        I3C[I3C 接口]
        SENSOR[BMI323 传感器]
    end

    APP --> BMI323
    APP --> BMI3
    BMI323 --> BMI3
    BMI323 --> COMMON
    BMI3 --> READ & WRITE & DELAY
    READ & WRITE --> SPI & I2C & I3C
    SPI & I2C & I3C --> SENSOR
```

### 2.3 关键设计

- **函数指针回调机制**：用户实现 SPI/I2C 的 `read`、`write` 和 `delay_us` 函数，通过 `bmi3_dev.intf_ptr` 传入
- **双设备结构体**：`bmi3_dev` 是通用设备句柄，`bmi3_sens_config` 是传感器配置结构体
- **特征使能/配置分离**：先调用 `bmi323_select_sensor()` 使能特征，再调用 `bmi323_set_sensor_config()` 配置参数

---

## 3. API 函数清单

### 3.1 初始化与复位

```mermaid
flowchart LR
    A[bmi323_init] --> B{读取芯片ID}
    B -->|0x0043| C[配置成功]
    B -->|其他| D[返回错误]
    E[bmi323_soft_reset] --> F[软复位]
    F --> G[寄存器恢复默认]
    H[bmi323_configure_enhanced_flexibility] --> I[写入配置数组]
```

| 函数 | 描述 | 所属文件 |
|------|------|----------|
| `bmi323_init()` | 传感器初始化入口，读取 Chip ID (0x0043) | bmi323.h |
| `bmi323_soft_reset()` | 软复位，寄存器恢复默认值 | bmi323.h |
| `bmi323_configure_enhanced_flexibility()` | 写入特征配置数组和版本 | bmi323.h |
| `bmi323_get_config_version()` | 读取当前配置版本 | bmi323.h |

### 3.2 寄存器读写

| 函数 | 描述 |
|------|------|
| `bmi323_set_regs(reg_addr, data, len, dev)` | 写入寄存器 |
| `bmi323_get_regs(reg_addr, data, len, dev)` | 读取寄存器（支持自动地址递增） |

### 3.3 传感器配置

```mermaid
flowchart TD
    A[获取默认配置] -->|bmi323_get_sensor_config| B[修改参数]
    B -->|修改cfg结构体字段| C[写入配置]
    C -->|bmi323_set_sensor_config| D[传感器应用新配置]
    E[使能特征] -->|bmi323_select_sensor| F[特征生效]
```

| 函数 | 描述 | 可配置特征 |
|------|------|------------|
| `bmi323_get_sensor_config()` | 读取传感器/特征当前配置 | ACCEL, GYRO, ANY_MOTION 等 |
| `bmi323_set_sensor_config()` | 写入传感器/特征配置 | 同上 |
| `bmi323_select_sensor()` | 使能/禁用传感器特征 | 所有特征 |

### 3.4 数据读取

| 函数 | 描述 |
|------|------|
| `bmi323_get_sensor_data()` | 读取加速度/陀螺仪/步数/方向/温度等数据 |
| `bmi323_get_sensor_time()` | 读取传感器内部时间戳 |

### 3.5 中断配置

```mermaid
flowchart LR
    CFG[bmi323_set_int_pin_config] --> INT1[INT1 引脚配置]
    CFG --> INT2[INT2 引脚配置]
    MAP[bmi323_map_interrupt] --> M1[映射特征中断到INT1]
    MAP --> M2[映射特征中断到INT2]
    STAT[bmi323_get_int1_status<br/>bmi323_get_int2_status] --> ST[读取中断状态]
```

| 函数 | 描述 |
|------|------|
| `bmi323_set_int_pin_config()` | 设置中断引脚电气特性（推挽/开漏、电平、脉冲/锁存） |
| `bmi323_get_int_pin_config()` | 读取中断引脚配置 |
| `bmi323_map_interrupt()` | 映射特征中断到 INT1/INT2 |
| `bmi323_get_int1_status()` | 读取 INT1 中断状态 |
| `bmi323_get_int2_status()` | 读取 INT2 中断状态 |

### 3.6 FIFO 操作

| 函数 | 描述 |
|------|------|
| `bmi323_set_fifo_config()` | 配置 FIFO 设置（使能加速/陀螺/温度 FIFO） |
| `bmi323_get_fifo_config()` | 读取 FIFO 配置 |
| `bmi323_set_fifo_wm()` | 设置 FIFO 水印（字为单位） |
| `bmi323_get_fifo_wm()` | 读取 FIFO 水印值 |
| `bmi323_get_fifo_length()` | 查询 FIFO 中有效数据长度 |
| `bmi323_read_fifo_data()` | 读取 FIFO 原始数据 |
| `bmi323_extract_accel()` | 从 FIFO 解析加速度数据帧 |
| `bmi323_extract_gyro()` | 从 FIFO 解析陀螺仪数据帧 |
| `bmi323_extract_temperature()` | 从 FIFO 解析温度数据帧 |

### 3.7 高级功能

| 函数 | 描述 |
|------|------|
| `bmi323_perform_self_test()` | 执行自检（加速度计/陀螺仪/两者） |
| `bmi323_perform_gyro_sc()` | 执行陀螺仪自校准（灵敏度/偏移） |
| `bmi323_perform_accel_foc()` | 执行加速度计快速偏移补偿 (FOC) |
| `bmi323_get_error_status()` | 读取错误状态寄存器 |
| `bmi323_get_feature_engine_error_status()` | 读取特征引擎错误状态 |
| `bmi323_set_command_register()` | 写入命令寄存器 |
| `bmi323_set_remap_axes()` | 设置轴重映射 |
| `bmi323_get_remap_axes()` | 读取当前轴重映射 |
| `bmi323_context_switch_selection()` | 选择上下文（手机/可穿戴/耳戴） |
| `bmi323_alternate_config_ctrl()` | 控制备选配置（低功耗切高性能） |
| `bmi323_read_alternate_status()` | 读取备选配置状态 |

### 3.8 用户增益/偏移管理

| 函数 | 描述 |
|------|------|
| `bmi323_get_acc_dp_off_dgain()` | 读取加速计自校准后的数字增益/偏移 |
| `bmi323_set_acc_dp_off_dgain()` | 写入加速计数字增益/偏移 |
| `bmi323_get_gyro_dp_off_dgain()` | 读取陀螺仪自校准后的数字增益/偏移 |
| `bmi323_set_gyro_dp_off_dgain()` | 写入陀螺仪数字增益/偏移 |
| `bmi323_get_user_acc_off_dgain()` | 读取用户设置的加速计增益/偏移 |
| `bmi323_set_user_acc_off_dgain()` | 写入用户设置的加速计增益/偏移 |

### 3.9 I3C 同步

| 函数 | 描述 |
|------|------|
| `bmi323_set_i3c_tc_sync_tph()` | 设置 I3C 同步数据采样率 |
| `bmi323_get_i3c_tc_sync_tph()` | 读取 I3C 同步采样率 |
| `bmi323_set_i3c_tc_sync_tu()` | 设置 I3C 同步时间单元 |
| `bmi323_get_i3c_tc_sync_tu()` | 读取 I3C 同步时间单元 |
| `bmi323_set_i3c_tc_sync_odr()` | 设置 I3C 同步输出数据率 |
| `bmi323_get_i3c_tc_sync_odr()` | 读取 I3C 同步 ODR |
| `bmi323_set_i3c_sync_i3c_tc_res()` | 使能 I3C 同步分辨率 |
| `bmi323_get_i3c_sync_i3c_tc_res()` | 读取 I3C 同步分辨率状态 |

---

## 4. 核心数据结构

### 4.1 `struct bmi3_dev` — 设备句柄

```mermaid
classDiagram
    class bmi3_dev {
        uint8_t chip_id
        uint8_t intf
        uint8_t dummy_byte
        uint8_t prev_context_sel
        void* intf_ptr
        bmi323_read_fptr_t read
        bmi323_write_fptr_t write
        bmi323_delay_us_fptr_t delay_us
        struct bmi3_remap* remap
        struct bmi3_feature_enable* feature
        struct bmi3_fifo_frame* fifo
        struct bmi3_alt_status* alt_status
        struct bmi3_self_calib_rslt* sc_rslt
        uint8_t* config_file_ptr
        uint16_t config_file_size
        uint8_t variant
    }
```

这是顶层设备结构体，用户必须填充：

| 字段 | 说明 |
|------|------|
| `intf` | 接口选择：`BMI3_SPI_INTF` 或 `BMI3_I2C_INTF` |
| `read` | 读函数指针 |
| `write` | 写函数指针 |
| `delay_us` | 微秒延时函数指针 |
| `intf_ptr` | 接口回调参数（如 SPI/I2C 设备 ID） |
| `config_file_ptr` | 配置数组指针（由 bmi323.c 内部定义） |

### 4.2 `struct bmi3_sens_config` — 传感器配置

```c
struct bmi3_sens_config {
    uint8_t type;           // 传感器类型 (BMI323_ACCEL/BMI323_GYRO/...)
    union {
        struct bmi3_accel_cfg acc_cfg;
        struct bmi3_gyro_cfg gyr_cfg;
        struct bmi3_any_mot_cfg any_mot;
        struct bmi3_no_mot_cfg no_mot;
        struct bmi3_step_counter_cfg step_counter;
        struct bmi3_tap_cfg tap;
        struct bmi3_orient_cfg orient;
        struct bmi3_flat_cfg flat;
        // ... 其他特征配置
    } cfg;
};
```

### 4.3 加速度计配置 (`bmi3_accel_cfg`)

```mermaid
classDiagram
    class bmi3_accel_cfg {
        uint8_t odr      输出数据率
        uint8_t range    量程 (±2/±4/±8/±16g)
        uint8_t filter_perf  滤波器性能
        uint8_t noise   噪声模式
        uint8_t usr_gain_off_en  用户增益偏移使能
    }
```

| ODR 值 | 频率 |
|--------|------|
| `BMI3_ACC_ODR_6_25HZ` | 6.25 Hz |
| `BMI3_ACC_ODR_12_5HZ` | 12.5 Hz |
| `BMI3_ACC_ODR_25HZ` | 25 Hz |
| `BMI3_ACC_ODR_50HZ` | 50 Hz |
| `BMI3_ACC_ODR_100HZ` | 100 Hz |
| `BMI3_ACC_ODR_200HZ` | 200 Hz |
| `BMI3_ACC_ODR_400HZ` | 400 Hz |
| `BMI3_ACC_ODR_800HZ` | 800 Hz |
| `BMI3_ACC_ODR_1600HZ` | 1600 Hz |

### 4.4 陀螺仪配置 (`bmi3_gyro_cfg`)

```mermaid
classDiagram
    class bmi3_gyro_cfg {
        uint8_t odr      输出数据率
        uint8_t range    量程
        uint8_t filter_perf  滤波器性能
        uint8_t noise   噪声模式
        uint8_t usr_gain_off_en  用户增益偏移使能
        uint8_t ois_en  OIS 使能
    }
```

| ODR 值 | 频率 |
|--------|------|
| `BMI3_GYR_ODR_6_25HZ` | 6.25 Hz |
| `BMI3_GYR_ODR_12_5HZ` | 12.5 Hz |
| `BMI3_GYR_ODR_25HZ` | 25 Hz |
| `BMI3_GYR_ODR_50HZ` | 50 Hz |
| `BMI3_GYR_ODR_100HZ` | 100 Hz |
| `BMI3_GYR_ODR_200HZ` | 200 Hz |
| `BMI3_GYR_ODR_400HZ` | 400 Hz |
| `BMI3_GYR_ODR_800HZ` | 800 Hz |
| `BMI3_GYR_ODR_1600HZ` | 1600 Hz |
| `BMI3_GYR_ODR_3200HZ` | 3200 Hz |
| `BMI3_GYR_ODR_6400HZ` | 6400 Hz |

### 4.5 中断引脚配置 (`bmi3_int_pin_config`)

```c
struct bmi3_int_pin_config {
    uint8_t pin_type;    // 推挽/开漏
    uint8_t pin_cfg;     // 电平/脉冲/锁存
};
```

### 4.6 中断映射 (`bmi3_map_int`)

```c
struct bmi3_map_int {
    uint8_t acc_drdy_int;       // 加速数据就绪
    uint8_t gyr_drdy_int;       // 陀螺数据就绪
    uint8_t temp_drdy_int;      // 温度数据就绪
    uint8_t any_motion_int;     // 任意运动
    uint8_t no_motion_int;      // 静止
    uint8_t sig_motion_int;     // 显著运动
    uint8_t step_det_int;       // 计步检测
    uint8_t step_counter_int;   // 计步器
    uint8_t tap_int;            // 敲击
    uint8_t tilt_int;           // 倾斜
    uint8_t orient_int;         // 方向
    uint8_t flat_int;           // 翻转
    uint8_t fwm_int;            // FIFO 水印
    uint8_t ffull_int;          // FIFO 满
    uint8_t err_int;            // 错误
    uint8_t i3c_sync_int;       // I3C 同步
};
```

取值：`BMI3_INT1` (0) 或 `BMI3_INT2` (1)，`BMI3_INT_DISABLE` (-1) 禁用。

---

## 5. API 使用流程

### 5.1 基本流程

```mermaid
flowchart TD
    A[1. 定义 bmi3_dev 结构体] --> B[2. 赋值函数指针<br/>read/write/delay_us]
    B --> C[3. 赋值 intf_ptr<br/>及接口类型 intf]
    C --> D[4. 调用 bmi323_init]
    D --> E[5. bmi323_configure_enhanced_flexibility<br/>写入配置数组]
    E --> F[6. 配置传感器<br/>获取默认配置->修改->写入]
    F --> G[7. 使能特征<br/>bmi323_select_sensor]
    G --> H[8. 配置中断<br/>引脚配置 + 中断映射]
    H --> I[9. 循环读取传感器数据<br/>或 FIFO 数据]
```

### 5.2 初始化代码示例 (伪代码)

```c
#include "bmi323.h"

int8_t user_spi_read(uint8_t reg, uint8_t *data, uint32_t len, void *intf_ptr) {
    // 平台相关 SPI 读取实现
    HAL_SPI_Receive(...);
    return BMI323_OK;
}

int8_t user_spi_write(uint8_t reg, const uint8_t *data, uint32_t len, void *intf_ptr) {
    // 平台相关 SPI 写入实现
    HAL_SPI_Transmit(...);
    return BMI323_OK;
}

void user_delay_us(uint32_t period, void *intf_ptr) {
    delay_us(period);
}

int main(void) {
    struct bmi3_dev dev = { 0 };
    int8_t rslt;

    dev.intf = BMI3_SPI_INTF;
    dev.read = user_spi_read;
    dev.write = user_spi_write;
    dev.delay_us = user_delay_us;
    dev.intf_ptr = &spi_handle;

    rslt = bmi323_init(&dev);
    if (rslt != BMI323_OK) return -1;

    rslt = bmi323_configure_enhanced_flexibility(&dev);
    if (rslt != BMI323_OK) return -1;

    // 配置加速度计
    struct bmi3_sens_config acc_cfg = { .type = BMI323_ACCEL };
    bmi323_get_sensor_config(&acc_cfg, 1, &dev);
    acc_cfg.cfg.acc.odr = BMI3_ACC_ODR_100HZ;
    acc_cfg.cfg.acc.range = BMI3_ACC_RANGE_2G;
    bmi323_set_sensor_config(&acc_cfg, 1, &dev);

    // 循环读取数据
    while (1) {
        struct bmi3_sensor_data data = { .type = BMI323_ACCEL };
        bmi323_get_sensor_data(&data, 1, &dev);
        printf("Acc: X=%d Y=%d Z=%d\n",
               data.sensor_data.acc.x,
               data.sensor_data.acc.y,
               data.sensor_data.acc.z);
        delay_ms(10);
    }
}
```

### 5.3 中断配置示例

```mermaid
sequenceDiagram
    participant User as 用户代码
    participant API as BMI323 API
    participant Sensor as BMI323

    User->>API: bmi323_set_int_pin_config(int_cfg)
    API->>Sensor: 写入 INT_CTRL 寄存器
    Sensor-->>API: 成功
    API-->>User: 返回 BMI323_OK

    User->>API: bmi323_map_interrupt(map_int)
    API->>Sensor: 写入 INT_MAP 寄存器
    Sensor-->>API: 成功
    API-->>User: 返回 BMI323_OK

    Note over Sensor: 中断条件触发

    Sensor-->>User: INT 引脚电平变化
    User->>API: bmi323_get_int1_status(&status)
    API->>Sensor: 读取 INT_STATUS 寄存器
    Sensor-->>API: 状态位
    API-->>User: 解析中断来源
```

---

## 6. 示例程序说明

| 示例目录 | 功能 |
|----------|------|
| `accel/` | 加速度计数据读取，含中断映射 |
| `accel_foc/` | 加速度计 FOC 校准 |
| `accel_gyro_temp/` | 同时读取加速度、陀螺仪、温度 |
| `gyro/` | 陀螺仪数据读取 |
| `temperature/` | 温度传感器读取 |
| `any_motion/` | 任意运动检测 |
| `no_motion/` | 静止检测 |
| `sig_motion/` | 显著运动检测 |
| `flat/` | 翻转检测（设备是否水平） |
| `orientation/` | 方向检测（横竖屏） |
| `tilt/` | 倾斜检测 |
| `tap/` | 单/双/三次敲击检测 |
| `step_counter/` | 计步器 |
| `step_detector/` | 计步检测 |
| `self_test/` | 自检（加速度计+陀螺仪） |
| `self_calibration/` | 陀螺仪自校准 |
| `axis_remap/` | 轴重映射 |
| `fifo_full_int/` | FIFO 满中断 |
| `fifo_watermark_int/` | FIFO 水印中断 |
| `alternate_config_*/` | 备选配置（低功耗切换） |
| `context_selection_*/` | 上下文选择（手机/可穿戴/耳戴） |
| `i3c_sync*/` | I3C 时间戳同步 |
| `mcu_alternate_config_*/` | MCU 控制备选配置 |

### 示例流程图 (accel)

```mermaid
flowchart TD
    A[bmi3_interface_init] --> B[bmi323_init]
    B --> C[bmi323_configure_enhanced_flexibility]
    C --> D[bmi323_get_sensor_config<br/>获取默认加速计配置]
    D --> E[配置 ODR=100Hz<br/>Range=±2g]
    E --> F[bmi323_set_sensor_config]
    F --> G[bmi323_set_int_pin_config]
    G --> H[bmi323_map_interrupt<br/>acc_drdy_int→INT1]
    H --> I[循环]
    I --> J{检查 INT1 引脚}
    J -->|有数据| K[bmi323_get_sensor_data<br/>读取 BMI323_ACCEL]
    K --> L[打印 X Y Z 值]
    L --> I
    J -->|无数据| I
```

---

## 7. 附录：寄存器映射

| 地址 | 名称 | 描述 |
|------|------|------|
| `0x00` | CHIP_ID | 芯片 ID = 0x43 (16位) |
| `0x02` | ERR_REG | 错误寄存器 |
| `0x03` | STATUS | 状态寄存器 |
| `0x04` | ACC_X_LSB | 加速度 X 低字节 |
| `0x05` | ACC_X_MSB | 加速度 X 高字节 |
| `0x06` | ACC_Y_LSB | 加速度 Y 低字节 |
| `0x07` | ACC_Y_MSB | 加速度 Y 高字节 |
| `0x08` | ACC_Z_LSB | 加速度 Z 低字节 |
| `0x09` | ACC_Z_MSB | 加速度 Z 高字节 |
| `0x0A` | GYR_X_LSB | 陀螺仪 X 低字节 |
| `0x0B` | GYR_X_MSB | 陀螺仪 X 高字节 |
| ... | ... | ... |
| `0x1C` | TEMP_LSB | 温度低字节 |
| `0x1D` | TEMP_MSB | 温度高字节 |
| `0x34` | FIFO_DATA | FIFO 数据寄存器 |
| `0x36` | FIFO_LEN | FIFO 长度寄存器 |
| `0x3E` | INT_STATUS_INT1 | INT1 中断状态 |
| `0x3F` | INT_STATUS_INT2 | INT2 中断状态 |
| `0x59` | INT_CTRL | 中断控制 |
| `0x5A` | INT_MAP | 中断映射 |
| `0x7C` | CMD | 命令寄存器 |

> 完整寄存器映射请参考 Datasheet: `Datasheet/bst-bmi323-ds000.pdf`

---

## 参考资料

- Datasheet: [bst-bmi323-ds000.pdf](Datasheet/bst-bmi323-ds000.pdf)
- 源码: [Source/](Source/)
- 示例: [Examples/](Examples/)
- 官方仓库: https://github.com/boschsensortec/BMI3XY_SensorAPI
