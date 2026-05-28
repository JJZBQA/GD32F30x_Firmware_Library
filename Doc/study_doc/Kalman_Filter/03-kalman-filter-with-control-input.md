# 阶段3 — 带控制输入的卡尔曼滤波：BMI323加速度计

> **目标：** 将BMI323加速度计的垂直加速度作为**控制输入**输入到卡尔曼滤波中，实现速度的即时跟踪，而无需等待滤波从高度测量中"推断"出来。
>
> **状态向量：** `x = [高度 h, 垂直速度 v]^T`（与阶段2相同）
>
> **新输入：** `u = a_z` — 来自BMI323的垂直加速度（m/s²）
>
> **新矩阵：** `B` — 控制输入矩阵
>
> **新代码：** `IMU/bmi323_hal.h/.c`, `IMU/kf_2d_input.h/.c`

---

## 目录

- [§3.1 问题：阶段2速度收敛太慢](#31-问题阶段2速度收敛太慢)
- [§3.2 加速度如何改变模型](#32-加速度如何改变模型)
- [§3.3 B矩阵 — 控制输入如何影响状态](#33-b矩阵--控制输入如何影响状态)
- [§3.4 带控制输入的修正KF方程](#34-带控制输入的修正kf方程)
- [§3.5 通过SPI读取BMI323加速度计](#35-通过spi读取bmi323加速度计)
- [§3.6 从原始ADC到m/s² — 加速度计校准](#36-从原始adc到ms²--加速度计校准)
- [§3.7 重力问题（阶段4预览）](#37-重力问题阶段4预览)
- [§3.8 C语言实现](#38-c语言实现)
- [§3.9 实验：提起-放下测试](#39-实验提起-放下测试)

---

## §3.1 问题：阶段2速度收敛太慢

在阶段2中，速度是从重复的高度测量中**间接估计**出来的：

```mermaid
flowchart TD
    subgraph "阶段2如何学习速度"
        S1["BMP280：h=10.00米"] --> S2["50毫秒后：BMP280：h=10.03米"]
        S2 --> S3["高度增加了3厘米，用时50毫秒"]
        S3 --> S4["推断速度：v=0.03/0.05=0.6 米/秒"]
        S4 --> S5["但这需要多次测量<br/>因为每次都有±35厘米的噪声！"]
    end

    subgraph "结果"
        R["速度收敛需要1-2秒。<br/>在快速机动期间，滤波明显滞后。"]
    end
```

**加速度计解决了这个问题：** 它直接测量加速度，告诉我们速度如何变化——即时地、200Hz、低噪声。

```mermaid
flowchart LR
    subgraph "没有加速度计"
        A1["高度测量<br/>↓（50Hz，嘈杂）<br/>速度推断缓慢"]
    end

    subgraph "有加速度计"
        B1["加速度测量<br/>↓（200Hz，干净）<br/>速度即时更新"]
        B2["高度测量<br/>↓（50Hz）<br/>长期漂移校正"]
    end

    subgraph "融合"
        C["带B*u的KF：<br/>速度 = 积分加速度<br/>+ BMP280高度校正"]
    end

    A1 --> C
    B1 --> C
    B2 --> C
```

---

## §3.2 加速度如何改变模型

### 物理：匀加速模型

```
旧模型（阶段2，匀速）：
    v_{k+1} = v_k                    "速度从不改变"
    h_{k+1} = h_k + v_k * dt        "位置由速度变化"

新模型（阶段3，带加速度）：
    v_{k+1} = v_k + a_z * dt         "速度由加速度变化"
    h_{k+1} = h_k + v_k * dt         "位置由速度变化"
    
    注意：为了更精确，位置方程也应该考虑
    间隔期间的加速度：
    h_{k+1} = h_k + v_k*dt + 0.5*a_z*dt^2   ← 完整运动学
```

```mermaid
flowchart TD
    subgraph "没有加速度输入"
        N1["t=0：h=10.0，v=0.0<br/>设备以2米/秒²向上加速"]
        N2["t=50毫秒：KF认为v=0（没有变化模型）<br/>位置意外：实际h高于预测"]
        N3["t=100毫秒：KF勉强开始向上调整v"]
        N4["t=500毫秒：KF最终收敛到正确的v≈1.0米/秒<br/>但已经落后了25厘米！"]
    end

    subgraph "带加速度输入"
        Y1["t=0：h=10.0，v=0.0<br/>设备以2米/秒²向上加速"]
        Y2["t=50毫秒：BMI323读取a_z=+2.0<br/>KF立即：v += 2.0*0.05 = 0.1米/秒"]
        Y3["t=100毫秒：KF：v=0.2米/秒<br/>位置预测包含了这个速度"]
        Y4["t=500毫秒：KF：v=1.0米/秒 — 完美跟踪<br/>零滞后！"]
    end

    N4 -.-> Y4
```

### 完整的状态方程

```
x_{k+1} = A * x_k + B * u_k + w_k

[ h_{k+1} ]   [ 1   dt ]   [ h_k ]   [ 0.5*dt^2 ]           
[         ] = [        ] * [     ] + [          ] * [a_z] + w_k
[ v_{k+1} ]   [ 0    1 ]   [ v_k ]   [    dt     ]           

    A (2×2)              x (2×1)      B (2×1)        u (1×1)
```

```mermaid
flowchart LR
    subgraph "A*x：状态转移（自由运动）"
        A["新高度 = 旧高度 + v*dt<br/>新速度 = 旧速度（不变）"]
    end

    subgraph "B*u：控制输入（强迫运动）"
        B["来自加速度的额外高度：0.5*a*dt^2<br/>来自加速度的额外速度：a*dt"]
    end

    subgraph "w：过程噪声（未建模效应）"
        W["随机扰动<br/>~N(0, Q)"]
    end

    A --> SUM["+"] --> X["x_{k+1}"]
    B --> SUM
    W --> SUM
```

---

## §3.3 B矩阵 — 控制输入如何影响状态

B矩阵是**传感器输入与状态变量之间的桥梁**：

### 从物理推导

```
从运动学（匀加速，间隔dt）：

    v(t+dt) = v(t) + a * dt
    h(t+dt) = h(t) + v(t)*dt + (1/2)*a*dt^2

改写为状态空间：
    [ h_{k+1} ]   [ 1   dt ]   [ h_k ]   [ 0.5*dt^2 ]
    [         ] = [        ] * [     ] + [          ] * a_z
    [ v_{k+1} ]   [ 0    1 ]   [ v_k ]   [    dt     ]
     
                  ^--- A ---^   ^--x--^   ^---- B ----^ ^-u-^
```

```mermaid
flowchart TD
    subgraph "B[0] = 0.5*dt^2 — 对位置的影响"
        B0["a_z = 2 米/秒²，dt = 0.05秒<br/>影响：0.5*2*0.05^2 = 0.0025米 = 2.5毫米<br/>加速度直接改变高度<br/>在单步中产生微小影响"]
    end

    subgraph "B[1] = dt — 对速度的影响"
        B1["a_z = 2 米/秒²，dt = 0.05秒<br/>影响：2*0.05 = 0.1 米/秒<br/>加速度改变速度<br/>这是更大的影响"]
    end

    subgraph "为什么位置项是0.5*dt^2？"
        B2["h变化 = v_初始*dt + 0.5*a*dt^2<br/>如果v_初始=0，h变化 = 0.5*a*dt^2<br/>这是从静止开始匀加速<br/>所经过的距离"]
    end
```

### 简化的B矩阵

一些实现将B简化为只影响速度（不直接改变位置）：

```
简化B：
    B = [ 0     ]     "加速度直接改变速度"
        [ dt    ]     "位置通过A*x（v*dt项）变化"

完整运动学B：
    B = [ 0.5*dt^2 ]  "加速度直接改变位置和速度"
        [   dt     ]
```

两者都有效。简化版本在实践中更常见，因为`A*x`项已经处理了来自速度的位置更新。简化版本中的`B*u`项只修正速度。

---

## §3.4 带控制输入的修正KF方程

只有**方程1（状态预测）**发生变化。方程2-5保持不变。

```mermaid
flowchart TD
    subgraph "预测 — 唯一的变化"
        OLD["阶段2（无输入）：<br/>x̂ = A * x̂"]
        NEW["阶段3（带输入）：<br/>x̂ = A * x̂ + B * u"]
        DIFF["+B*u项添加了<br/>加速度计读数的影响。<br/>其他一切保持不变！"]
    end

    OLD --> DIFF
    NEW --> DIFF
```

### 完整的修正算法

```
初始化：
    x̂ = [第一个BMP280高度, 0]^T
    P = diag(1, 1)
    A = [1, dt; 0, 1]
    B = [0.5*dt^2, dt]^T     ← 新增！
    H = [1, 0]
    Q, R = 调参值

每个循环（50毫秒）：
    1. 读取BMI323 → a_z (米/秒²)        ← 新增：获取控制输入
    2. x̂ = A * x̂ + B * a_z               ← 修正：包含加速度
    3. P = A * P * A^T + Q               ← 不变
    4. 读取BMP280 → z (高度)
    5. K = P * H^T / (H * P * H^T + R)   ← 不变
    6. x̂ = x̂ + K * (z - H * x̂)           ← 不变
    7. P = (I - K * H) * P               ← 不变
```

### 直观理解：B*u的作用

```mermaid
flowchart TD
    subgraph "测量之前（预测阶段）"
        P1["没有B*u：<br/>x̂_pred = [10.0, 0.5]（速度不变，高度增加v*dt）"]
        P2["有B*u（a_z = +2.0 米/秒²）：<br/>x̂_pred = [10.0+0.5*0.05+0.5*2*0.05^2, 0.5+2*0.05]<br/>       = [10.0275, 0.6]"]
        P3["预测已经考虑了<br/>加速度！所以当BMP280测量到<br/>10.03时，新息只有0.0025米 —<br/>滤波几乎不需要修正。<br/>→ 快速跟踪，低滞后。"]
    end

    P1 -.-> P2 --> P3
```

---

## §3.5 通过SPI读取BMI323加速度计

你的项目已经包含了`Utilities/Third_Party/BMI323/`中的BMI323驱动库，以及`IMU/spi0.c`中的SPI0驱动。以下是将它们连接起来的方法：

### 硬件连接

```mermaid
flowchart LR
    subgraph "GD32F303CBT6"
        PA4["PA4 → CS（片选）"]
        PA5["PA5 → SCK（时钟）"]
        PA6["PA6 ← MISO（主入从出）"]
        PA7["PA7 → MOSI（主出从入）"]
    end

    subgraph "BMI323"
        CS["CSB（引脚5）"]
        SCK["SCK（引脚7）"]
        SDO["SDO（引脚6）"]
        SDI["SDI（引脚4）"]
    end

    PA4 --> CS
    PA5 --> SCK
    PA6 --> SDO
    PA7 --> SDI
```

### BMI323 HAL层 — 将Bosch驱动连接到我们的SPI

Bosch BMI323驱动使用函数指针进行总线访问。我们需要实现三个回调函数：

```mermaid
flowchart TD
    subgraph "函数指针（设置在bmi3_dev结构体中）"
        FP1["read(uint8_t reg, uint8_t *data, uint32_t len, void *intf)"]
        FP2["write(uint8_t reg, const uint8_t *data, uint32_t len, void *intf)"]
        FP3["delay_us(uint32_t period, void *intf)"]
    end

    subgraph "我们的实现（bmi323_hal.c）"
        IMP1["bmi323_spi_read(): CS置低 → 发送(reg|0x80) → 读取len字节 → CS置高"]
        IMP2["bmi323_spi_write(): CS置低 → 发送reg → 发送len字节 → CS置高"]
        IMP3["bmi323_delay_us(): 基于SysTick的微秒延迟"]
    end

    FP1 --> IMP1
    FP2 --> IMP2
    FP3 --> IMP3
```

### SPI读取序列

```mermaid
sequenceDiagram
    participant MCU as GD32F303 SPI0
    participant BMI as BMI323

    Note over MCU: CS = 低电平
    MCU->>BMI: 发送: reg_addr | 0x80（读标志）
    MCU->>BMI: 发送: 哑字节 0x00
    BMI-->>MCU: 返回: data[0]
    MCU->>BMI: 发送: 哑字节 0x00
    BMI-->>MCU: 返回: data[1]
    Note over MCU: ... 为len字节重复
    Note over MCU: CS = 高电平
```

### HAL实现草图（`IMU/bmi323_hal.c`）

```c
#include "bmi323_hal.h"
#include "spi0.h"
#include "systick.h"

/* BMI323 SPI读取回调 */
static BMI323_INTF_RET_TYPE bmi323_spi_read(
    uint8_t reg_addr, uint8_t *reg_data, uint32_t len, void *intf_ptr)
{
    (void)intf_ptr;
    spi0_cs_low();

    /* 发送寄存器地址，读标志置位 */
    spi0_tx_rx_byte(reg_addr | 0x80);  /* R/W位=1表示读取 */

    /* 读取数据字节 */
    for (uint32_t i = 0; i < len; i++) {
        reg_data[i] = spi0_tx_rx_byte(0x00); /* 发送哑字节，接收数据 */
    }

    spi0_cs_high();
    return BMI323_INTF_RET_SUCCESS;
}

/* BMI323 SPI写入回调 */
static BMI323_INTF_RET_TYPE bmi323_spi_write(
    uint8_t reg_addr, const uint8_t *reg_data, uint32_t len, void *intf_ptr)
{
    (void)intf_ptr;
    spi0_cs_low();

    /* 发送寄存器地址（写：R/W位=0） */
    spi0_tx_rx_byte(reg_addr & 0x7F);

    /* 写入数据字节 */
    for (uint32_t i = 0; i < len; i++) {
        spi0_tx_rx_byte(reg_data[i]);
    }

    spi0_cs_high();
    return BMI323_INTF_RET_SUCCESS;
}

/* BMI323延迟回调（微秒） */
static void bmi323_delay_us(uint32_t period, void *intf_ptr)
{
    (void)intf_ptr;
    /* 使用DWT周期计数器实现微秒延迟 */
    uint32_t start = DWT_CYCCNT;
    uint32_t cycles = period * (SystemCoreClock / 1000000);
    while ((DWT_CYCCNT - start) < cycles);
}

/* 初始化BMI323并配置加速度计 */
int bmi323_hal_init(struct bmi3_dev *dev)
{
    int8_t rslt;

    /* 1. 分配函数指针 */
    dev->read      = bmi323_spi_read;
    dev->write     = bmi323_spi_write;
    dev->delay_us  = bmi323_delay_us;
    dev->intf      = BMI3_SPI_INTF;
    dev->read_write_len = 32;  /* 最大SPI突发长度 */

    /* 2. 初始化BMI323（读取芯片ID，执行软复位） */
    rslt = bmi323_init(dev);
    if (rslt != BMI323_OK) return rslt;

    /* 3. 配置加速度计：
     *    - 量程：±16g
     *    - 输出数据率：200Hz
     *    - 带宽：正常模式
     */
    struct bmi3_sens_config accel_cfg;
    accel_cfg.type = BMI323_ACCEL;
    rslt = bmi323_get_sensor_config(&accel_cfg, 1, dev);
    if (rslt != BMI323_OK) return rslt;

    accel_cfg.cfg.acc.odr       = BMI3_ACC_ODR_200HZ;
    accel_cfg.cfg.acc.range     = BMI3_ACC_RANGE_16G;
    accel_cfg.cfg.acc.bwp       = BMI3_ACC_BW_NORMAL;
    accel_cfg.cfg.acc.filter_perf = BMI3_PERF_OPT_MODE;

    rslt = bmi323_set_sensor_config(&accel_cfg, 1, dev);
    if (rslt != BMI323_OK) return rslt;

    return BMI323_OK;
}
```

---

## §3.6 从原始ADC到m/s² — 加速度计校准

### 转换公式

```
BMI323输出为LSB（最低有效位）。
转换取决于所选量程：

量程       灵敏度        1 LSB =
±2g         16384 LSB/g    0.000598 毫米/秒²
±4g         8192 LSB/g     0.001196 毫米/秒²
±8g         4096 LSB/g     0.002392 毫米/秒²
±16g        2048 LSB/g     0.004784 毫米/秒²   ← 我们使用这个

原始值（int16）→ 加速度（米/秒²）：
    a_g = raw / 灵敏度
    a_mps2 = a_g * 9.80665

示例：raw = 4096 → a_g = 4096/2048 = 2.0g → a_mps2 = 19.61 米/秒²
```

```mermaid
flowchart LR
    ADC["BMI323 ADC<br/>int16原始值<br/>例如，4096"] --> LSb["÷ 2048<br/>（±16g量程的灵敏度）"] --> G["= 2.0 g<br/>（重力单位）"] --> MPS["× 9.80665<br/>（g → 米/秒²）"] --> OUT["= 19.61 米/秒²<br/>（垂直加速度）"]
```

### 重力偏移 — 关键！

当设备静止在桌面上时，Z轴加速度计读取约+1g（9.81米/秒²）——因为它测量的是**重力**向下拉。

```mermaid
flowchart TD
    subgraph "设备平放在桌面上（屏幕向上）"
        F1["加速度计Z轴：+1g（+9.81米/秒²）"]
        F2["这不是加速度 — 是重力"]
        F3["a_z_true = a_z_measured - 9.81"]
        F4["对于运动检测：a_z_true = 0（静止）"]
    end

    subgraph "设备以2米/秒²向上加速"
        M1["加速度计Z轴：+1.2g（+11.81米/秒²）"]
        M2["a_z_true = 11.81 - 9.81 = +2.0米/秒² ✓"]
    end

    subgraph "设备自由落体"
        D1["加速度计Z轴：0g（0米/秒²）"]
        D2["a_z_true = 0 - 9.81 = -9.81米/秒² ✓"]
    end
```

### 但是：如果设备倾斜怎么办？

```
如果设备倾斜，滚转角=20°，俯仰角=10°：
    Z轴不再指向正下方。
    测量的Z轴值不是纯垂直加速度。
    
    z_measured = a_true_z * cos(roll) * cos(pitch) + g * cos(roll) * cos(pitch)
    
    没有姿态校正，你会得到错误的垂直加速度。
    这就是为什么我们需要阶段4（EKF姿态估计）。
```

```mermaid
flowchart TD
    subgraph "正确的重力补偿需要姿态"
        ATT["滚转角=20°<br/>俯仰角=10°"] --> ROT["旋转矩阵<br/>R(roll, pitch)"]
        ROT --> PROJ["a_world = R * a_body"]
        PROJ --> SUB["a_z_vertical = a_world_z - g"]
        SUB --> USE["在B*u中使用a_z_vertical"]
    end
```

**对于阶段3，我们假设设备保持水平（滚转角≈0，俯仰角≈0）。** 阶段4将消除这个假设。

---

## §3.7 重力问题（阶段4预览）

```mermaid
flowchart TD
    subgraph "阶段3假设（简化）"
        A1["设备水平<br/>滚转角=0，俯仰角=0"]
        A2["Z轴 = 真正的垂直方向"]
        A3["a_z = a_z_measured - 9.81"]
    end

    subgraph "真实世界（阶段4要求）"
        R1["设备在运动中倾斜"]
        R2["Z轴 ≠ 真正的垂直方向"]
        R3["需要知道滚转角和俯仰角<br/>来将加速度投影到世界坐标系"]
        R4["→ 阶段4：EKF姿态估计"]
    end

    A1 -.-> R1
    A2 -.-> R2
    A3 -.-> R3
    R3 --> R4
```

**目前：** 在测试期间尽量保持设备水平。垂直加速度近似在倾斜<~5度时有效。

---

## §3.8 C语言实现

### 头文件：`IMU/kf_2d_input.h`

```c
#ifndef KF_2D_INPUT_H
#define KF_2D_INPUT_H

typedef struct {
    float x[2];     /* 状态：[高度（米），速度（米/秒）] */
    float P[4];     /* 协方差（按行存储的2×2矩阵） */
    float A[4];     /* 状态转移：[1, dt; 0, 1] */
    float B[2];     /* 控制输入：[0.5*dt^2, dt]^T */
    float H[2];     /* 测量：[1, 0] */
    float Q[4];     /* 过程噪声（对角2×2） */
    float R;        /* 测量噪声（标量） */
    float dt;       /* 时间步长 */
} kf_2d_input_t;

void kf_2di_init(kf_2d_input_t *kf, float alt0, float dt,
                 float q_alt, float q_vel, float r);
void kf_2di_predict(kf_2d_input_t *kf, float u);
void kf_2di_update(kf_2d_input_t *kf, float z);
void kf_2di_get_state(const kf_2d_input_t *kf, float *h, float *v);
void kf_2di_get_covariance(const kf_2d_input_t *kf, float *p_hh, float *p_vv);

#endif
```

### 实现：`IMU/kf_2d_input.c`

```c
#include "kf_2d_input.h"

void kf_2di_init(kf_2d_input_t *kf, float alt0, float dt,
                 float q_alt, float q_vel, float r)
{
    kf->x[0] = alt0;   /* 初始高度 */
    kf->x[1] = 0.0f;   /* 初始速度猜测 */

    kf->P[0] = 1.0f; kf->P[1] = 0.0f;
    kf->P[2] = 0.0f; kf->P[3] = 1.0f;

    kf->A[0] = 1.0f; kf->A[1] = dt;
    kf->A[2] = 0.0f; kf->A[3] = 1.0f;

    /* 新增：B矩阵 */
    kf->B[0] = 0.5f * dt * dt;   /* 加速度对位置的影响 */
    kf->B[1] = dt;               /* 加速度对速度的影响 */

    kf->H[0] = 1.0f; kf->H[1] = 0.0f;

    kf->Q[0] = q_alt; kf->Q[1] = 0.0f;
    kf->Q[2] = 0.0f; kf->Q[3] = q_vel;

    kf->R = r;
    kf->dt = dt;
}

void kf_2di_predict(kf_2d_input_t *kf, float u)
{
    float a00 = kf->A[0], a01 = kf->A[1], a10 = kf->A[2], a11 = kf->A[3];
    float p00 = kf->P[0], p01 = kf->P[1], p10 = kf->P[2], p11 = kf->P[3];
    float x0_old = kf->x[0], x1_old = kf->x[1];

    /* --- 方程1（修正）：x = A * x + B * u --- */
    kf->x[0] = a00 * x0_old + a01 * x1_old + kf->B[0] * u;
    kf->x[1] = a10 * x0_old + a11 * x1_old + kf->B[1] * u;

    /* --- 方程2：P = A * P * A^T + Q（不变） --- */
    float t00 = a00 * p00 + a01 * p10;
    float t01 = a00 * p01 + a01 * p11;
    float t10 = a10 * p00 + a11 * p10;
    float t11 = a10 * p01 + a11 * p11;

    kf->P[0] = t00 * a00 + t01 * a01 + kf->Q[0];
    kf->P[1] = t00 * a10 + t01 * a11 + kf->Q[1];
    kf->P[2] = t10 * a00 + t11 * a01 + kf->Q[2];
    kf->P[3] = t10 * a10 + t11 * a11 + kf->Q[3];
}

void kf_2di_update(kf_2d_input_t *kf, float z)
{
    float h0 = kf->H[0], h1 = kf->H[1];
    float p00 = kf->P[0], p01 = kf->P[1], p10 = kf->P[2], p11 = kf->P[3];

    /* 创新协方差 */
    float hp0 = h0 * p00 + h1 * p10;
    float hp1 = h0 * p01 + h1 * p11;
    float S = hp0 * h0 + hp1 * h1 + kf->R;

    /* 卡尔曼增益（2×1） */
    float K0 = (p00 * h0 + p01 * h1) / S;
    float K1 = (p10 * h0 + p11 * h1) / S;

    /* 状态更新 */
    float y = z - (h0 * kf->x[0] + h1 * kf->x[1]);
    kf->x[0] += K0 * y;
    kf->x[1] += K1 * y;

    /* 协方差更新 */
    float ikh00 = 1.0f - K0 * h0;
    float ikh01 = -K0 * h1;
    float ikh10 = -K1 * h0;
    float ikh11 = 1.0f - K1 * h1;

    kf->P[0] = ikh00 * p00 + ikh01 * p10;
    kf->P[1] = ikh00 * p01 + ikh01 * p11;
    kf->P[2] = ikh10 * p00 + ikh11 * p10;
    kf->P[3] = ikh10 * p01 + ikh11 * p11;
}
```

### 主循环：整合所有组件

```mermaid
flowchart TD
    subgraph "每个50毫秒循环"
        S1["1. 读取BMI323加速度计<br/>→ ax_raw, ay_raw, az_raw（3×int16）"]
        S2["2. 转换：a_z = (az_raw/2048.0 - 1.0) * 9.81<br/>（假设设备水平）"]
        S3["3. kf_2di_predict(&kf, a_z)<br/>→ 使用加速度传播状态"]
        S4["4. 读取BMP280 → 压力 → 绝对高度"]
        S5["5. kf_2di_update(&kf, abs_altitude)<br/>→ 用气压计修正状态"]
        S6["6. kf_2di_get_state(&kf, &h, &v)<br/>→ 输出滤波后的高度和速度"]
    end

    S1 --> S2 --> S3 --> S4 --> S5 --> S6
```

```c
/* main.c：BMI323 + BMP280融合 */

#include "bmi323_hal.h"
#include "kf_2d_input.h"

static struct bmi3_dev     bmi_dev;
static struct bmi3_sensor_data bmi_data;
static kf_2d_input_t       kf;

int main(void)
{
    /* ... 系统初始化，I2C初始化，SPI初始化 ... */

    /* 初始化BMI323（SPI） */
    int8_t rslt = bmi323_hal_init(&bmi_dev);
    if (rslt != BMI323_OK) {
        printf("BMI323初始化失败：%d\n", rslt);
        while(1);
    }
    printf("BMI323正常：芯片ID=0x%04X\n", bmi_dev.chip_id);

    /* 获取第一个BMP280读数用于KF初始化 */
    bmp280_read_pressure_temperature(&pres_raw, &temp_raw);
    float first_alt = altitude_abs((float)pres_raw / 100.0f);

    /* 初始化带控制输入的2D KF：
     *   dt = 0.05秒（50毫秒）
     *   Q_alt = 0.0001，Q_vel = 0.005
     *   R = 5.0
     */
    kf_2di_init(&kf, first_alt, 0.05f, 0.0001f, 0.005f, 5.0f);
    /*                        dt    Q_alt     Q_vel    R
     * 注意：Q_vel比阶段2小，因为加速度计
     * 直接提供速度信息 — 模型更准确。 */

    uint32_t last_cycle = 0;

    while (1)
    {
        /* === 读取BMI323加速度计 === */
        bmi323_get_sensor_data(&bmi_data, 1, &bmi_dev); /* 仅加速度 */
        /* bmi_data.acc.x, .y, .z 为LSB（±16g量程） */

        /* === 转换为米/秒²（水平设备假设） === */
        float az_g     = (float)bmi_data.acc.z / 2048.0f;   /* g */
        float az_mps2  = (az_g - 1.0f) * 9.80665f;         /* 米/秒²，减去重力 */

        /* === KF预测（使用加速度输入） === */
        kf_2di_predict(&kf, az_mps2);

        /* === 每50毫秒读取BMP280 === */
        uint32_t now = get_tick_ms();
        if (now - last_cycle >= 50) {
            last_cycle = now;

            bmp280_read_pressure_temperature(&pres_raw, &temp_raw, &bmp_dev);
            float pres_hpa = (float)pres_raw / 100.0f;
            float temp_c   = (float)temp_raw / 100.0f;

            /* === KF更新（使用气压计） === */
            sf_process_baro(&sf, pres_hpa, temp_c);
        }

        /* === 输出结果 === */
        float h_filt, v_est;
        kf_2di_get_state(&kf, &h_filt, &v_est);
        printf("h=%.2f v=%.3f a=%.3f\r\n", h_filt, v_est, az_mps2);

        delay_us(5000); /* 5毫秒 = 200Hz循环 */
    }
}
```

---

## §3.9 实验：提起-放下测试

### 设置

```
1. 将设备平放在桌面上（屏幕向上）—— 这是水平假设
2. 等待2秒让KF收敛（h ≈ 0，v ≈ 0）
3. 快速向上提起设备约50厘米，保持1秒
4. 快速放回桌面
5. 观察串口输出
```

### 预期结果

```mermaid
flowchart TD
    subgraph "阶段1：提起（0.0秒 - 0.3秒）"
        P1["a_z > 0（向上加速度）<br/>B*u立即生效<br/>v迅速变为正<br/>h开始增加"]
    end

    subgraph "阶段2：匀速上升（0.3秒 - 0.5秒）"
        P2["a_z ≈ 0（匀速）<br/>v保持为正<br/>h继续线性增加<br/>BMP280测量确认h"]
    end

    subgraph "阶段3：减速/停止（0.5秒 - 0.6秒）"
        P3["a_z < 0（向下减速）<br/>v回到~0<br/>h停止变化"]
    end

    subgraph "阶段4：保持（0.6秒 - 1.5秒）"
        P4["a_z ≈ 0，v ≈ 0，h ≈ 0.50米<br/>BMP280校正微调h"]
    end

    subgraph "阶段5：放下（1.5秒 - 2.0秒）"
        P5["a_z < 0 → v为负 → h减少 → 回到~0米"]
    end

    P1 --> P2 --> P3 --> P4 --> P5
```

### 性能对比

| 测试指标 | 仅BMP280 | 1D KF（阶段1） | 2D KF（阶段2） | 2D KF+BMI323（阶段3） |
|----------|----------|----------------|----------------|------------------------|
| 静止状态噪声 | ±0.5米 | ±0.03米 | ±0.04米 | ±0.04米 |
| 0.5米/秒运动滞后 | 0.05秒 | 0.3秒 | 0.1秒 | **~0.02秒** |
| 0.5秒时速度误差 | 不适用 | 不适用 | ±0.3米/秒 | **±0.05米/秒** |
| 保持期间跟踪 | 良好 | 良好 | 良好 | **优秀** |
| 需要水平设备？ | 否 | 否 | 否 | **是（直到阶段4）** |

```mermaid
flowchart LR
    subgraph "性能演进"
        E1["阶段1：<br/>仅平滑，运动期间滞后"] --> E2["阶段2：<br/>速度推断，滞后减少"]
        E2 --> E3["阶段3：<br/>直接加速度输入，近零滞后"]
        E3 --> E4["阶段4（下一阶段）：<br/>姿态补偿，任意方向工作"]
    end
```

---

**阶段3的关键要点：**

> 加速度计通过控制输入矩阵B提供关于速度变化的**直接、即时信息**。KF不再需要等待1-2秒让速度从高度测量中收敛，而是立即更新速度：`v += a_z * dt`。BMP280仍然提供绝对高度参考来校正漂移。

**关键限制：** 这仅在设备**水平**时有效，因为我们假设Z轴加速度计读数代表纯垂直加速度（减去重力后）。当设备倾斜时，加速度计的Z轴混合了垂直和水平分量。**阶段4通过EKF姿态估计解决这个问题。**

**[下一阶段：阶段4 — 扩展卡尔曼滤波姿态估计 →](04-extended-kalman-filter-attitude.md)**