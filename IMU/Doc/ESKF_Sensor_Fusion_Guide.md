# GD32F303 IMU 传感器融合 — ESKF 400Hz 方案详解

> 面向小白用户的完整技术文档，包含算法原理、代码架构、参数调优和版本对比。

---

## 目录

1. [系统概览](#1-系统概览)
2. [代码架构](#2-代码架构)
3. [算法原理 — ESKF 从零讲起](#3-算法原理--eskf-从零讲起)
4. [实现细节](#4-实现细节)
5. [参数调优指南](#5-参数调优指南)
6. [与旧版 EKF+互补滤波 对比](#6-与旧版-ekf互补滤波-对比)
7. [50Hz CSV 数据输出](#7-50hz-csv-数据输出)
8. [扩展指南](#8-扩展指南)
9. [文件索引](#9-文件索引)

---

## 1. 系统概览

### 1.1 硬件平台

```
GD32F303CBT6  Cortex-M4F @ 120MHz
  SPI0 --- BMI323 (IMU, 400Hz)   PA4/PA5/PA6/PA7
  SPI0 --- BMP280 (气压计)        PA8-CS (共享总线)
  USART0 - 调试终端               PA9/PA10 @ 921600
  TIMER5 - 400Hz 硬件定时器       内部APB1
  GPIO  -- LED                    PC13
```

### 1.2 运行时架构

```mermaid
graph TB
    subgraph Hardware
        TIMER5["TIMER5<br/>400Hz ISR"]
        BMI323["BMI323<br/>SPI 400Hz"]
        BMP280["BMP280<br/>SPI ~22.5Hz"]
    end
    subgraph RTOS["ChibiOS/RT Kernel"]
        SEM["semaphore_t<br/>fusion_timer_sem"]
        SYS["SysTick 1ms"]
    end
    subgraph Threads
        ESKF_T["sensor_fusion_eskf_thread<br/>P+3 4096B"]
        PRINT_T["imu_print_thread<br/>P+2 2048B"]
        BLINK_T["blink_print_thread<br/>P+1 256B"]
    end
    subgraph Shared
        OUT["fusion_output_t<br/>g_fusion_out"]
    end
    TIMER5 -->|"chSemSignalI()"| SEM
    SEM -->|"chSemWait()"| ESKF_T
    BMI323 -->|"bmi3_read_all()"| ESKF_T
    BMP280 -->|"bmp280_hal_read()"| ESKF_T
    ESKF_T -->|"写入"| OUT
    OUT -->|"读取"| PRINT_T
    PRINT_T -->|"printf CSV"| USART["USART0 调试口"]
    SYS -->|"chThdSleepUntil"| PRINT_T
```

### 1.3 时间线

```mermaid
sequenceDiagram
    participant T5 as TIMER5 ISR
    participant SEM as Semaphore
    participant ESKF as ESKF Thread (P+3)
    participant PRINT as Print Thread (P+2)
    Note over T5: 每 2.5ms 触发一次 (400Hz)
    T5->>SEM: chSemSignalI()
    SEM->>ESKF: chSemWait() 解除阻塞
    activate ESKF
    ESKF->>ESKF: 读 BMI323 (SPI, ~30us)
    ESKF->>ESKF: ESKF Predict (陀螺积分)
    ESKF->>ESKF: ESKF Update Accel (加速度修正)
    ESKF->>ESKF: 检查 BMP280 状态
    alt BMP280 有新数据
        ESKF->>ESKF: ESKF Update Baro (气压修正)
    end
    ESKF->>ESKF: 静止检测 + Vz 衰减
    ESKF->>ESKF: 写 g_fusion_out
    deactivate ESKF
    ESKF->>SEM: chSemWait() (再次阻塞)
    Note over PRINT: 每 20ms 唤醒一次 (50Hz)
    PRINT->>PRINT: 读 g_fusion_out
    PRINT->>PRINT: printf CSV
```

---

## 2. 代码架构

### 2.1 模块依赖图

```mermaid
graph TD
    subgraph App["应用层 IMU/App/"]
        MAIN["main.c"]
        FUSION["sensor_fusion_eskf.c/h"]
        PRINT["imu_print.c/h"]
    end
    subgraph Lib["算法库 IMU/Lib/"]
        ESKF["attitude_eskf.c/h<br/>6D ESKF"]
    end
    subgraph Driver["驱动层 IMU/Driver/"]
        TIMER["timer5.c/h"]
        SPI["spi0.c/h"]
        BMI_HAL["bmi323_hal.c/h"]
        BMP_HAL["bmp280_hal.c/h"]
    end
    subgraph Third["第三方库"]
        BMI3["bmi323.c / bmi3.c"]
        BMP["bmp280.c"]
    end
    subgraph RTOS["ChibiOS/RT"]
        CH["ch.h / chsem.h"]
    end
    MAIN --> TIMER
    MAIN --> SPI
    FUSION --> ESKF
    FUSION --> BMI_HAL
    FUSION --> BMP_HAL
    FUSION --> TIMER
    PRINT --> FUSION
    BMI_HAL --> BMI3
    BMP_HAL --> BMP
```

### 2.2 ESKF 算法流程

```mermaid
flowchart LR
    S1["BMI323 acc gyr"] -->|"400Hz"| HAL1["bmi323_hal<br/>LSB->物理量"]
    HAL1 -->|"m/s2 rad/s"| P["eskf_predict()<br/>四元数+z/vz积分<br/>协方差传播"]
    S2["BMP280 pres temp"] -->|"~22.5Hz"| HAL2["bmp280_hal<br/>读取+补偿"]
    HAL2 -->|"hPa"| BARO["气压->高度"]
    BARO -->|"z_baro"| B["eskf_update_baro()<br/>修正dz dvz dbias"]
    P --> A["eskf_update_accel()<br/>重力方向修正dtheta"]
    A --> INJ["误差注入 名义态"]
    B --> INJ
    INJ --> OUT["fusion_output_t<br/>欧拉角/高度/速度/偏置"]
    OUT --> PT["imu_print_thread<br/>50Hz CSV"]
```

### 2.3 文件结构树

```
IMU/
  App/
    main.c                    [*] 入口: timer5_init + 线程创建
    main_threads.c/h          [*] 线程 WORKING_AREA 定义
    sensor_fusion_eskf.c/h    [*] 400Hz 融合线程 (新)
    sensor_fusion.c/h         [.] 旧版 200Hz (保留不动)
    imu_print.c/h             [*] 50Hz CSV 打印 (新)
    app_led.c/h               [.] LED 驱动
  Driver/
    timer5.c/h                [*] TIMER5 400Hz + ISR (新)
    spi0.c/h                  [.] SPI0 总线
    bmi323_hal.c/h            [.] BMI323 硬件抽象
    bmp280_hal.c/h            [.] BMP280 硬件抽象
  Lib/
    attitude_eskf.c/h         [*] 6D ESKF 核心算法 (新)
    attitude_ekf.c/h          [.] 旧版 4D EKF (保留不动)
    altitude.c/h              [.] 旧版高度 KF (保留)
  Config/
    chconf.h                  [*] 启用 SEMAPHORES
    gd32f30x_it.c             [.] 中断服务 (未改动)
  Doc/
    ESKF_Sensor_Fusion_Guide.md  [*] 本文档
```

> [*] = 本次新增/修改  [.] = 旧版保留


---

## 3. 算法原理 — ESKF 从零讲起

### 3.1 为什么需要卡尔曼滤波器？

想象你测量一个物体的高度：

- **气压计**告诉你的高度有噪声 (±0.5m), 而且更新很慢 (~20Hz)
- **加速度计积分**得到的相对高度更新快 (400Hz), 但会漂移 (误差随时间累积)

你需要**融合**两个传感器取长补短。卡尔曼滤波器就是**数学上最优**的融合工具。

### 3.2 从 KF -> EKF -> ESKF 的演变

```
KF (Kalman Filter)
  线性系统: x = [位置, 速度]
  -> 问题: 旋转不是线性的!

EKF (Extended Kalman Filter)
  非线性系统, 一阶线性化
  状态: q = [q0,q1,q2,q3] (四元数, 4D)
  -> 问题: 4分量但只有3自由度 -> 协方差奇异!

ESKF (Error-State Kalman Filter)  <- 我们用这个
  把状态拆成两部分:
  +- 名义态: 四元数/高度/速度/偏置 (运动学)
  +- 误差态: 微小角度误差/高度误差 (KF估计)

  优势:
  - 误差态维度 = 自由度数 (无冗余)
  - 误差永远小 -> 线性化始终有效
  - 协方差非奇异 -> 数值稳定
  - 每次修正后误差清零 -> 不积累
```

### 3.3 坐标系

```
导航系 (Navigation): X=前, Y=右, Z=上 (ENU)
机体系 (Body):       X=前, Y=右, Z=上

四元数 q: v_n = R(q) * v_b  (机体->导航)
重力: g_n = [0, 0, -G]; 反作用力: [0, 0, +G]

静止时加速度计体坐标读数: a_b = [0, 0, G]
```

### 3.4 状态定义

```
名义态 (Nominal State):
  q[4]   = 姿态四元数 (自由传播, 始终模长=1)
  z      = 高度 (m)
  vz     = 垂直速度 (m/s)
  a_bias = Z轴加速度偏置 (m/s2)

误差态 (Error State) -- 由 KF 估计:
  dtheta[3] = [dth_x, dth_y, dth_z]  旋转误差 (rad)
  dz        = 高度误差 (m)
  dvz       = 速度误差 (m/s)
  da_bias   = 偏置误差 (m/s2)

总维度: 6D | 协方差 P: 6x6 矩阵 (36个浮点数)
```

### 3.5 三步流程详解

#### Step 1: Predict (预测) — 400Hz, 每帧执行

```
输入: gyr[3] (rad/s), acc_body[3] (m/s2), dt = 0.0025s

1) 姿态传播:
   omega = gyr - gyro_bias
   q_new = q_rot(omega*dt) [*] q_old

2) 高度速度传播:
   a_n = R(q) * acc_body           (旋转到导航系)
   a_linear = a_n[2] - G - a_bias  (去除重力和偏置)
   z  += vz*dt + 0.5*a_linear*dt^2
   vz += a_linear*dt

3) 协方差传播:
   F = I + F_c*dt  (6x6 状态转移)
   P = F*P*F^T + Q*dt
   Q = diag(gyr_noise^2, acc_noise^2, bias_rw^2)
```

#### Step 2: Accel Update (加速度修正) — 400Hz

只在 |acc| ~= G_ref 时执行 (无外部加速度)。

```
1) 预测重力方向 (在机体系):
   gx = G * 2*(q1*q3 - q0*q2)
   gy = G * 2*(q2*q3 + q0*q1)
   gz = G * (q0^2 - q1^2 - q2^2 + q3^2)

2) 新息: y = acc - g_pred (3x1)

3) 雅可比: H = [[g_pred]x]  (skew-symmetric 3x3)
   H_full = [H_3x3 | 0_3x3]  (6x3->6x6中的前3列)

4) 卡尔曼更新:
   S = H*P*H^T + R_acc  (3x3)
   K = P*H^T*S^{-1}      (6x3)
   dx = K*y              (6x1)

5) 注入: q <- q_rot(dx[0],dx[1],dx[2]) [*] q
   名义态 += dx[3:5]
6) P = (I - K*H)*P
```

#### Step 3: Baro Update (气压修正) — ~22.5Hz

```
1) z_baro = pressure_to_altitude(pres, P_ref) - Base_Altitude
   y = z_baro - z  (标量)

2) H = [0, 0, 0, 1, 0, 0]  (只观测 dz)
   S = H*P*H^T + R_baro      (标量)
   K = P*H^T / S              (6x1)
   dx = K*y                   (修正全部6个误差态!)

3) 注入: q <- dtheta*q; z+=dz; vz+=dvz; a_bias+=da_bias
4) P = (I - K*H)*P
```

> **关键**: 气压修正时不仅修正高度! 因为 P 是全相关的 (6x6),
> 高度误差可能来自姿态误差 (俯仰错 -> az算错 -> z漂移),
> ESKF 会同时修正 dtheta。这是 EKF+互补滤波做不到的!

### 3.6 协方差矩阵 P 的含义

| 元素 | 含义 | 增大的时机 | 减小的时机 |
|------|------|-----------|-----------|
| P[0][0]-P[2][2] | dtheta 不确定度 | Predict (陀螺噪声) | Accel Update |
| P[3][3] | dz 不确定度 | Predict (加速度噪声) | Baro Update |
| P[4][4] | dvz 不确定度 | Predict (加速度噪声) | Baro Update |
| P[5][5] | da_bias 不确定度 | Predict (随机游走) | Baro Update |
| P[i][j] (i!=j) | 交叉相关 | 耦合传播 | 联合观测更新 |

---

## 4. 实现细节

### 4.1 硬件定时器 TIMER5

```c
// timer5.c - 400Hz 精确触发
// 60MHz / ((599+1) * (249+1)) = 60MHz / 150000 = 400Hz
cfg.prescaler = 599;  // CK_CNT = 60MHz/600 = 100kHz
cfg.period    = 249;  // 100kHz/250 = 400Hz

// ISR 只做两件事: 清标志 + 通知线程 (不能做耗时运算!)
void TIMER5_IRQHandler(void) {
    CH_IRQ_PROLOGUE();               // ChibiOS ISR入口
    chSysLockFromISR();              // 关调度
    timer_interrupt_flag_clear(TIMER5, TIMER_INT_FLAG_UP);
    chSemSignalI(&fusion_timer_sem); // 唤醒线程
    chSysUnlockFromISR();            // 开调度
    CH_IRQ_EPILOGUE();               // ISR出口(可能切换线程)
}
```

> ISR中做EKF运算=灾难: 会阻塞SysTick导致系统崩溃

### 4.2 信号量机制

```
融合线程:                   TIMER5 ISR:
  while(1) {                   ...
    chSemWait(&sem) <-阻塞     chSemSignalI(&sem)
    // 400Hz工作               }
  }

信号量初始=0。chSemWait见0->阻塞。ISR Signal->唤醒线程。
```

### 4.3 线程优先级

| 线程 | 优先级 | 理由 |
|------|--------|------|
| ESKF fusion | P+3 (最高) | 400Hz实时期限, >2.5ms丢帧 |
| imu_print | P+2 | 50Hz输出, 不能被打断 |
| blink | P+1 | 500ms LED, 无实时要求 |

### 4.4 静止检测与Vz衰减

```c
// 条件: |az_earth| < 0.2 m/s2 && gyro_mag < 0.05 rad/s
// 连续40帧=100ms -> is_static=true
// 任何运动立即退出静止

if (is_static) {
    vz *= 0.9899;  // 每帧衰减~1%
    if (|vz| < 0.001) vz = 0;  // 1mm/s死区
}
```

> 为什么ESKF外部衰减: 天气气压慢变(~0.1hPa/min)会被a_bias吸收,
> 外部衰减提供硬约束: 绝对静止时速度=0

### 4.5 标定流程

```c
// 自动触发: g_cal_request = true (上电)
// 手动触发: fusion_eskf_request_calibrate()

eskf_calibrate():
  1. 陀螺零偏: 400样本平均 (静止1s)
  2. G_ref: 加速度幅值平均 (本地重力)
  3. 气压基准: 多样本气压高度平均 -> P_ref, Base_Altitude
  4. 重置ESKF: z=0, vz=0, a_bias=0
```

标定接口 `fusion_eskf_request_calibrate()` 可被CLI或GPIO调用。

---

## 5. 参数调优指南

### 5.1 参数速查表

| 参数 | 当前值 | 含义 |
|------|--------|------|
| ESKF_DT | 0.0025 | 400Hz步长(s) |
| GYR_NOISE_STD | 0.05 | 陀螺白噪声σ (rad/s) |
| ACC_NOISE_STD | 1.47 | 加速度计白噪声σ (m/s2 = 0.15g) |
| BARO_NOISE_STD | 0.5 | 气压计观测噪声σ (m) |
| BIAS_RW_STD | 0.001 | 偏置随机游走σ (m/s2/sqrt(Hz)) |
| ACC_MAG_THRESHOLD | 0.15g | 加速度模长门限 |
| STATIC_COUNT_THRESH | 40 | 静止检测帧数(=100ms) |
| STATIC_VZ_DECAY | 0.9899 | Vz衰减系数(等效200Hz的0.98) |

### 5.2 各参数调参实例

#### GYR_NOISE_STD

| 场景 | 建议值 | 效果 |
|------|--------|------|
| 桌面静止测试 | 0.02 | 姿态非常稳定 |
| 温和运动 | 0.05 (当前) | 平衡 |
| 剧烈飞行 | 0.10 | 快速转动后迅速收敛 |

**调试**: 静止时roll/pitch波动>1deg -> 增大; 转动后回正>2s -> 减小

#### ACC_NOISE_STD

| 场景 | 建议值 | 效果 |
|------|--------|------|
| 准静态 | 0.5 m/s2 | 姿态对加速度敏感 |
| 温和运动 | 1.5 (当前) | 平衡 |
| 高频振动 | 3.0 | 抗振动, 依赖陀螺更多 |

**调试**: 快速移动时姿态"跳跃" -> 增大; 姿态响应慢 -> 减小

#### BARO_NOISE_STD

| 场景 | 建议值 | 效果 |
|------|--------|------|
| 室内恒压 | 0.2 m | 高度响应快 |
| 室外有风 | 0.5 (当前) | 平衡 |
| 剧烈气压变化 | 1.0 | 平滑但滞后 |

**调试**: 稳定时高度在+/-0.5m内抖动 -> 增大; 高度收敛>5s -> 减小

#### BIAS_RW_STD

| 场景 | 建议值 | 效果 |
|------|--------|------|
| 短时飞控 | 0.0005 | 偏置固定 |
| 长时间运行 | 0.001 (当前) | 允许适应慢变 |
| 温度变化大 | 0.005 | 快速跟踪温漂 |

**调试**: 静止30s看a_bias一直漂 -> 增大; a_bias快速摆动 -> 减小

### 5.3 调参决策树

```
问题: 姿态抖动大?
|-- 静止时也抖? -> YES: 增大GYR_NOISE 或 减小ACC_NOISE
|-- 只有运动时抖? -> YES: 减小ACC_NOISE(更信陀螺)
|-- 快转后回正慢? -> YES: 减小GYR_NOISE(协方差快增)

问题: 高度不准?
|-- 稳定环境波动>0.3m? -> YES: 增大BARO_NOISE
|-- 运动后收敛慢? -> YES: 减小BARO_NOISE
|-- 静止时慢慢漂? -> YES: 减小STATIC_VZ_DECAY 或 增大BIAS_RW

问题: yaw一直转?
|-- 无磁力计 -> yaw必然漂移。考虑接入磁力计或GPS双天线
```

---

## 6. 与旧版 EKF+互补滤波 对比

### 6.1 架构差异

```mermaid
graph TB
    subgraph OLD["旧版 sensor_fusion.c"]
        O1["BMI323 200Hz"] --> O2["4x4 EKF"]
        O2 --> O3["Roll/Pitch/Yaw"]
        O1 --> O4["互补滤波 K1 K2 K3"]
        O5["BMP280 22.5Hz"] --> O4
        O4 --> O6["高度/速度"]
        N1["两个独立估计器, 姿态高度不通讯"]
    end
    subgraph NEW["新版 sensor_fusion_eskf.c"]
        NN1["BMI323 400Hz"] --> NN2["6x6 ESKF"]
        NN3["BMP280 22.5Hz"] --> NN2
        NN2 --> NN4["Roll/Pitch/Yaw 高度/速度/偏置"]
        NN5["统一估计器, 全耦合交叉修正"]
    end
```

### 6.2 维度对比

| 维度 | 旧版 EKF | 新版 ESKF | 优劣 |
|------|---------|-----------|------|
| 姿态状态 | 4D四元数 | 3D误差角 | ESKF: 最小表示无奇异 |
| 高度状态 | 互补滤波(K1/K2/K3) | 3D ESKF中 | ESKF: 最优增益, 无需手动调K |
| 协方差 | 4x4 | 6x6 全耦合 | ESKF: 姿态-高度交叉修正 |
| 增益 | 手动经验值 | K=PHT/R 数学最优 | ESKF: 自适应噪声 |
| 频率 | 200Hz | 400Hz | ESKF: 2x采样率 |
| 定时 | chThdSleep轮询 | TIMER5 ISR驱动 | ESKF: 抖动更低 |
| 数值稳定 | 四元数归一化 | 误差清零+协方差重置 | ESKF: 更优 |
| 计算量 | 轻(~0.5us) | 中(~2us) | EKF更轻但差别可忽略 |

### 6.3 高度修正代码对比

#### 旧版: 互补滤波 (手动调参)

```c
#define COMPL_K1 0.40f  // 试出来的, 不知道是否最优!
#define COMPL_K2 0.08f
#define COMPL_K3 0.01f

float error = z_baro - z_est;
z_est  += COMPL_K1 * error;   // 位置
v_z    += COMPL_K2 * error;   // 速度
a_bias -= COMPL_K3 * error;   // 偏置
```

#### 新版: ESKF (数学最优, 无需手动调参)

```c
// K = P*H^T / (H*P*H^T + R_baro)  自动计算!
// P大(不确定) -> K大(信传感器)
// P小(自信) -> K小(信内部积分)
float y = z_baro - z;
float H[6] = {0,0,0, 1,0,0};
dx = K * y;  // 修正所有6个误差态!
// dx[0:2]修正姿态 -> 俯仰错导致的高度误差也被修正!
// dx[3]  修正高度
// dx[4]  修正速度
// dx[5]  修正偏置
```

### 6.4 选择建议

| 需求 | 推荐 |
|------|------|
| 快速原型不想调参 | 旧版EKF |
| 精确高度/室外 | **新版ESKF** |
| 高频振动(>50Hz) | **新版ESKF** (400Hz抗混叠) |
| 要加磁力计/GPS | **新版ESKF** (加观测即可) |
| 内存<2KB | 旧版EKF |

---

## 7. 50Hz CSV 数据输出

### 7.1 格式

```
frame,roll,pitch,yaw,tilt,alt_m,alt_rel,pres_hpa,temp_c,
az_earth,vz,a_bias,acc_x,acc_y,acc_z,gyr_x,gyr_y,gyr_z,
q0,q1,q2,q3,static,baro_upd
```

### 7.2 字段说明

| 字段 | 单位 | 说明 |
|------|------|------|
| frame | - | 帧序号 |
| roll/pitch/yaw | deg | ZYX欧拉角 |
| tilt | deg | 机体系Z轴与重力方向夹角 |
| alt_m | m | 绝对海拔(ESKF+Base_Altitude) |
| alt_rel | m | 相对高度(标定基准偏移) |
| pres_hpa | hPa | 气压(BMP280) |
| temp_c | degC | 温度(BMP280) |
| az_earth | m/s2 | 地球系垂直线加速度(去重力) |
| vz | m/s | 垂直速度(ESKF) |
| a_bias | m/s2 | Z轴偏置(ESKF) |
| acc_x/y/z | g | 机体加速度(原始) |
| gyr_x/y/z | rad/s | 机体角速度(去零偏) |
| q0-q3 | - | 四元数[w,x,y,z] |
| static | 0/1 | 静止标志 |
| baro_upd | 0/1 | 气压更新标志 |

### 7.3 Python解析

```python
import pandas as pd
df = pd.read_csv("serial_log.csv")
print(df[["roll","pitch","yaw","alt_rel","vz"]].describe())
df[["alt_rel"]].plot()
```

---

## 8. 扩展指南

### 8.1 加磁力计 (yaw修正)

磁力计解决yaw无限漂移。在attitude_eskf.c新增:

```c
void eskf_update_mag(attitude_eskf_t *f,
    float mx, float my, float mz, float R_mag) {
    // 1. 预测: mag_pred = R(q)^T * mag_ref
    // 2. 新息: y = mag_meas - mag_pred
    // 3. H = [[mag_pred]x]  (只修正dtheta)
    // 4. KF更新+注入
}
```

### 8.2 触发标定

```c
// CLI命令:
static cmd_err_t cmd_cal(int argc, char **argv, cmd_io_t *io) {
    fusion_eskf_request_calibrate();
    return CMD_OK;
}

// GPIO按键中断:
void EXTI0_IRQHandler(void) {
    exti_interrupt_flag_clear(EXTI_0);
    fusion_eskf_request_calibrate();
}
```

### 8.3 调整频率

```
频率 = 60,000,000 / ((prescaler+1)*(period+1))
200Hz: prescaler=599, period=499  适应低功耗
400Hz: prescaler=599, period=249  <- 当前
800Hz: prescaler=299, period=249  高频振动

需同步调整: ESKF_DT, STATIC_COUNT_THRESH, STATIC_VZ_DECAY
```

### 8.4 添加新传感器

只需3步:
1. 定义观测模型 h(x) 和雅可比 H
2. 实现 eskf_update_xxx() (参考 eskf_update_baro)
3. 在400Hz循环中按传感器数据率调用

可扩展: 磁力计 GPS位置速度 视觉里程计 UWB定位

---

## 9. 文件索引

| 文件 | 行数 | 说明 |
|------|------|------|
| attitude_eskf.h | 36 | ESKF结构体+7个API |
| attitude_eskf.c | 240 | predict/accel/baro/旋转/注入 |
| timer5.h | 6 | 信号量声明 |
| timer5.c | 32 | TIMER5初始化+ISR |
| sensor_fusion_eskf.h | 50 | 参数宏+fusion_output_t |
| sensor_fusion_eskf.c | 270 | 融合线程: 初始化+标定+循环 |
| imu_print.h | 6 | 打印线程声明 |
| imu_print.c | 48 | 50Hz CSV输出 |

### 参考资料

- Sola, J. "Quaternion kinematics for the error-state Kalman filter" (arXiv:1711.02508)
- Groves, P.D. "Principles of GNSS, Inertial, and Multisensor Integrated Navigation"
- BMI323 Datasheet (Bosch)
- BMP280 Datasheet (Bosch)
- ChibiOS/RT 7.0 Documentation

---

> 最后更新: 2026-06-08 | 版本: 1.0
