# 阶段2 — 二维矩阵卡尔曼滤波：高度 + 速度

> **目标：** 将KF扩展到两个状态变量（使用矩阵）。即使只测量高度，也能估计速度！
>
> **状态向量：** `x = [高度 h, 垂直速度 v]^T`
>
> **测量：** BMP280气压计（仅测量高度）
>
> **新代码：** `IMU/kf_2d.h`, `IMU/kf_2d.c`
>
> **关键洞察：** 卡尔曼滤波可以通过协方差矩阵**推断**速度，即使只测量高度。

---

## 目录

- [§2.1 为什么添加速度？](#21-为什么添加速度)
- [§2.2 系统建模](#22-系统建模)
- [§2.3 矩阵KF五条方程](#23-矩阵kf五条方程)
- [§2.4 协方差矩阵P讲述的故事](#24-协方差矩阵p讲述的故事)
- [§2.5 手工2×2矩阵运算](#25-手工2×2矩阵运算)
- [§2.6 逐步手工计算](#26-逐步手工计算)
- [§2.7 C语言实现](#27-c语言实现)
- [§2.8 比较1D与2D性能](#28-比较1d与2d性能)

---

## §2.1 为什么添加速度？

### 一维KF的局限性

```mermaid
flowchart TD
    subgraph "一维KF：只知道高度"
        A1["x = [高度] ← 单个值"]
        A2["模型：'高度保持不变'"]
        A3["可以平滑，但不能预测"]
        A4["如果以0.5 m/s向上移动，<br/>滤波总是'感到意外'<br/>并且滞后于真实值"]
    end

    subgraph "二维KF：知道高度和速度"
        B1["x = [高度, 速度]^T ← 两个值"]
        B2["模型：'高度变化 = 速度 × 时间'"]
        B3["可以预测下一个位置"]
        B4["如果以0.5 m/s向上移动，<br/>滤波预测下一个位置<br/>没有滞后！"]
    end

    A4 -.-> B4
```

### 物理直观理解

```mermaid
flowchart LR
    subgraph "在时间t"
        T1["h = 10.0米<br/>v = +0.5 米/秒"]
    end

    subgraph "物理预测在时间t+dt"
        T2["h_new = h + v*dt = 10.0 + 0.5*0.05 = 10.025米<br/>v_new = v = +0.5 米/秒<br/>（匀速运动 — 无加速度）"]
    end

    subgraph "BMP280在时间t+dt测量"
        T3["z = 10.03米<br/>（真实10.025 + 噪声0.005）"]
    end

    subgraph "KF比较"
        T4["预测：10.025米 ← 来自物理模型<br/>测量：10.030米 ← 来自BMP280<br/>差异：仅0.005米！（非常小的意外）<br/>→ 滤波几乎不修正，保持在轨道上"]
    end

    T1 --> T2
    T2 --> T4
    T3 --> T4
```

**与一维KF对比：** 没有速度时，滤波预测"相同高度"（10.0米），测量10.03米，看到0.03米的意外 — 大6倍！一维KF滞后因为它不理解趋势。

---

## §2.2 系统建模

### 状态向量

```
x = [ h ]    h = 高度（米）
    [ v ]    v = 垂直速度（米/秒），向上为正
```

### 状态转移矩阵A — 物理模型

```
物理模型：匀速运动

    h_{k+1} = h_k + v_k * dt      "高度变化 = 速度 × 时间"
    v_{k+1} = v_k                 "速度保持不变（无外力）"

矩阵形式：
    [ h_{k+1} ]   [ 1   dt ]   [ h_k ]
    [         ] = [        ] * [     ]
    [ v_{k+1} ]   [ 0    1 ]   [ v_k ]

    x_{k+1} = A * x_k

    其中 A = [ 1   dt ]
              [ 0    1 ]
              dt = 0.05秒（50毫秒采样周期）
```

```mermaid
flowchart TD
    subgraph "矩阵A的含义 — 逐行"
        R1["第1行：[1, dt] → '新高度 = 旧高度 + 旧速度×时间'"]
        R2["第2行：[0,  1] → '新速度 = 旧速度（不变）'"]
    end

    subgraph "可视化状态转移"
        V1["t=0:  [h=10.0, v=0.5]<br/>         ↓ A * x<br/>t=1:  [h=10.025, v=0.5]<br/>         ↓ A * x<br/>t=2:  [h=10.050, v=0.5]"]
    end

    R1 -.- V1
    R2 -.- V1
```

### 测量矩阵H — 我们能观察到什么

```
BMP280仅测量高度。我们不能直接测量速度。

    z_k = H * x_k = [ 1   0 ] * [ h_k ]
                                [ v_k ]
         = 1*h_k + 0*v_k = h_k

    H = [ 1   0 ]   （1行，2列 — 将2D状态映射到1D测量）
```

```mermaid
flowchart LR
    subgraph "H作为选择器"
        S1["状态：[h=10.025, v=0.5]<br/>H = [1, 0]<br/>z = H * x = 10.025"]
        S2["提取高度，忽略速度"]
    end

    S1 --> S2
```

### 完整系统

```mermaid
flowchart TD
    subgraph "状态方程（预测）"
        SE["x_{k+1} = A * x_k + w_k<br/><br/>A = [1  dt]<br/>     [0   1]<br/><br/>w_k ~ N(0, Q)<br/>Q = 过程噪声协方差（2×2）"]
    end

    subgraph "测量方程（观测）"
        ME["z_k = H * x_k + v_k<br/><br/>H = [1  0]<br/><br/>v_k ~ N(0, R)<br/>R = 测量噪声协方差（1×1标量）"]
    end

    subgraph "关键问题"
        KQ["如果我们只测量高度（H=[1,0]），<br/>滤波如何估计速度？<br/>答案：通过P矩阵中的协方差。<br/>当高度变化时，速度是相关的！"]
    end

    SE --> KQ
    ME --> KQ
```

---

## §2.3 矩阵KF五条方程

```mermaid
flowchart TD
    subgraph Init["初始化"]
        I1["x̂ = [第一个BMP280读数, 0]^T  ← 猜测速度=0"]
        I2["P = [1   0]  ← 高度不确定性高，初始无速度知识"]
        I3["     [0   1]"]
    end

    subgraph Predict["预测步骤（每个循环）"]
        P1["1. x̂ = A * x̂           ← 向前预测状态"]
        P2["2. P = A * P * A^T + Q ← 向前传播不确定性"]
    end

    subgraph Update["更新步骤"]
        U1["3. K = P * H^T * (H * P * H^T + R)^(-1)  ← 卡尔曼增益（2×1）"]
        U2["4. x̂ = x̂ + K * (z - H * x̂)               ← 融合预测与测量"]
        U3["5. P = (I - K * H) * P                    ← 减少不确定性"]
    end

    Init --> Predict
    Predict --> Update
    Update --> Predict
```

### 逐方程解释（物理意义）

**方程1 — 状态预测：**
```
x̂_{k|k-1} = A * x̂_{k-1|k-1}

[ h_pred ]   [ 1   dt ]   [ h_old ]   [ h_old + v_old*dt ]
[        ] = [        ] * [       ] = [                   ]
[ v_pred ]   [ 0    1 ]   [ v_old ]   [ v_old             ]

"基于当前位置和速度预测位置"
```

**方程2 — 协方差预测：**
```
P_{k|k-1} = A * P_{k-1|k-1} * A^T + Q

A*P*A^T项通过动力学传播旧的不确定性。
+Q项增加不确定性（我们不100%确定模型是完美的）。

P在此步骤增长 → 我们对预测变得不那么确定。
```

```mermaid
flowchart LR
    subgraph "协方差传播可视化"
        C1["P_before:"]
        C1a["○  （小圆）"]
        C2["P_after预测:"]
        C2a["◎ （大圆，增加了Q）"]
    end

    C1 --> C2
```

**方程3 — 卡尔曼增益：**
```
K = P_{k|k-1} * H^T * (H * P_{k|k-1} * H^T + R)^(-1)

对于我们的情况（H = [1, 0]）：
K = [ K_h ]   （2×1向量 — 高度状态增益，速度状态增益）
    [ K_v ]

K_h：我们应该根据测量调整高度多少？
K_v：我们应该根据测量调整速度多少？
     （即使我们没有测量速度！）

这是魔法：当高度测量与预测不一致时，
部分误差归因于速度误差。
```

**方程4 — 状态更新：**
```
x̂_{k|k} = x̂_{k|k-1} + K * (z_k - H * x̂_{k|k-1})

[ h_new ]   [ h_pred ]   [ K_h ]                   
[       ] = [        ] + [     ] * (z_measured - h_pred)
[ v_new ]   [ v_pred ]   [ K_v ]                   

高度和速度都被修正！
速度修正取决于h和v之间的协方差。
```

**方程5 — 协方差更新：**
```
P_{k|k} = (I - K * H) * P_{k|k-1}

I = [1  0]  （2×2单位矩阵）
    [0  1]

P缩小 → 在纳入测量后我们变得更确定。
```

---

## §2.4 协方差矩阵P讲述的故事

### P结构

```
    [ P_hh   P_hv ]
P = [             ]
    [ P_vh   P_vv ]

P_hh = 高度估计的方差   （单位：m²）
P_vv = 速度估计的方差   （单位：(m/s)²）
P_hv = P_vh = h和v之间的协方差   （单位：m * m/s）
```

### P如何演变 — 间接速度估计的关键

```mermaid
flowchart TD
    subgraph "步骤0：初始状态"
        S0["P0 = [1  0]<br/>      [0  1]<br/>尚无相关性<br/>h和v的误差相互独立"]
    end

    subgraph "步骤1：预测之后"
        S1["A*P*A^T传播不确定性：<br/>P_hv变为非零！<br/>h的不确定性流入v的不确定性<br/>通过矩阵A=[1, dt; 0, 1]"]
    end

    subgraph "步骤2：测量更新"
        S2["BMP280测量高度<br/>h被修正 → P_hh减小<br/>但v也被修正！<br/>P_hv > 0意味着'h和v的误差相关'<br/>因此修正h也改善了v的估计"]
    end

    subgraph "多次循环之后"
        S3["P收敛到稳态：<br/>P_hh ≈ 0.03  （低高度不确定性）<br/>P_vv ≈ 0.01  （低速度不确定性）<br/>P_hv ≈ 0.01  （中等相关性）<br/>滤波已'学习'了速度！"]
    end

    S0 --> S1 --> S2 --> S3
```

### P_hv — 秘密成分

```
P_hv（高度和速度误差之间的协方差）使得
仅从高度测量中估计速度成为可能。

如果 P_hv = 0： "如果我的高度估计错了，
                它不会告诉我关于速度的任何信息。"
                → 速度永远不会被修正 → 保持在初始猜测值

如果 P_hv > 0： "如果我的高度估计太高，
                我的速度估计可能也太高
                （我移动得比想象中快）。"
                → 高度测量也有助于修正速度！
                
A矩阵产生这种相关性：
    A = [1, dt] → 时间k的h误差在时间k+1变成h和v的误差
    A*P*A^T自然在P中产生非对角线项。
```

```mermaid
flowchart TD
    subgraph "为什么P_hv自然出现"
        N1["t=0: P = [1, 0; 0, 1] （无相关性）"]
        N2["P_pred = A*P*A^T<br/>= [1, dt; 0, 1]*[1, 0; 0, 1]*[1, 0; dt, 1]"]
        N3["= [1+dt^2, dt; dt, 1]<br/>P_hv = dt = 0.05! → 相关性出现了！"]
        N4["现在h的误差和v的误差是关联的"]
        N5["高度的测量提供了关于速度的信息"]
    end

    N1 --> N2 --> N3 --> N4 --> N5
```

---

## §2.5 手工2×2矩阵运算

由于我们在MCU上运行，这些运算需要手工编写。以下是2状态KF所需的操作：

### 矩阵-向量乘法（用于A*x̂）

```c
// y = A * x   （都是2×1）
// [y0]   [a00  a01]   [x0]
// [y1] = [a10  a11] * [x1]

y0 = a00*x0 + a01*x1;
y1 = a10*x0 + a11*x1;
```

```mermaid
flowchart LR
    subgraph "可视化"
        V["a00*x0 → y0 ← a01*x1<br/>a10*x0 → y1 ← a11*x1<br/><br/>每个输出是A的一行与向量x的点积"]
    end
```

### 矩阵-矩阵乘法（用于A*P）

```c
// C = A * B   （都是2×2）
// [c00  c01]   [a00  a01]   [b00  b01]
// [c10  c11] = [a10  a11] * [b10  b11]

c00 = a00*b00 + a01*b10;
c01 = a00*b01 + a01*b11;
c10 = a10*b00 + a11*b10;
c11 = a10*b01 + a11*b11;
```

### 矩阵转置 + 乘法（用于A*P*A^T）

```c
// 第一步：temp = A * P
float t00 = a00*p00 + a01*p10;
float t01 = a00*p01 + a01*p11;
float t10 = a10*p00 + a11*p10;
float t11 = a10*p01 + a11*p11;

// 第二步：P_new = temp * A^T
// A^T = [a00, a10; a01, a11]  （行变列）
p_new00 = t00*a00 + t01*a01;
p_new01 = t00*a10 + t01*a11;
p_new10 = t10*a00 + t11*a01;
p_new11 = t10*a10 + t11*a11;
```

### 标量除法（用于卡尔曼增益分母）

```c
// S = H * P * H^T + R   （在我们的情况下是标量，因为H是1×2）
// H = [h0, h1] = [1, 0]

// H*P = [h0*p00 + h1*p10,  h0*p01 + h1*p11]
//     = [p00, p01]  （因为h0=1, h1=0）

// (H*P)*H^T = p00*1 + p01*0 = p00
// S = p00 + R
```

**这是关键的简化！** 因为我们的系统中H = [1, 0]，创新协方差`S = P_hh + R` — 仅是一个浮点数。不需要矩阵求逆！

### 2×2矩阵求逆（虽然我们的H不需要，但供参考）

```c
// 2×2矩阵的逆：[a b; c d]
det = a*d - b*c;       // 行列式
inv_a =  d / det;
inv_b = -b / det;
inv_c = -c / det;
inv_d =  a / det;
```

---

## §2.6 逐步手工计算

让我们追踪第一次测量，看看速度估计是如何工作的。这是理解KF最重要的练习。

**设置：**
- 真实状态：h = 10.0米, v = +0.5 米/秒（向上移动）
- dt = 0.05秒, R = 5.0（BMP280噪声）
- Q = diag([0.0001, 0.001]) — 小的高度噪声，中等的速度噪声

**初始化：**
```
x̂ = [10.32, 0]^T       ← 第一个BMP280读数作为高度，猜测v=0
P = [1, 0; 0, 1]       ← 两个状态都有很高的不确定性
```

**步骤1：测量z = 10.75（BMP280在t+50ms的读数）**

```mermaid
flowchart TD
    subgraph "预测"
        PRE1["x̂_pred = A * x̂<br/>= [1, 0.05; 0, 1] * [10.32, 0]^T<br/>= [10.32 + 0.05*0, 0]^T<br/>= [10.32, 0]^T<br/>（速度为0，所以高度不变）"]
        PRE2["P_pred = A*P*A^T + Q<br/>A*P*A^T 简化为：<br/>P=[1+0.0025, 0.05; 0.05, 1]<br/>加上Q：<br/>P=[1.0026, 0.05; 0.05, 1.001]"]
    end

    subgraph "新息（创新）"
        INN["z - H*x̂ = 10.75 - 10.32 = +0.43<br/>'BMP280说我们比预测高43厘米'"]
    end

    subgraph "卡尔曼增益"
        KG["S = H*P*H^T + R = P_hh + R = 1.0026 + 5.0 = 6.0026"]
        KG2["K = P * H^T / S<br/>= [1.0026, 0.05]^T / 6.0026<br/>= [0.1671, 0.0083]^T"]
        KG3["K_h = 0.167  （高度增益）<br/>K_v = 0.008  （速度增益！）"]
    end

    subgraph "更新"
        UPD1["x̂ = x̂_pred + K * (z - H*x̂_pred)<br/>h_new = 10.32 + 0.167*0.43 = 10.392<br/>v_new = 0 + 0.008*0.43 = 0.0034"]
        UPD2["速度估计从0改善到0.0034！<br/>测量说'我们比预期高'之后，<br/>滤波认为'也许我们在向上移动'"]
    end

    PRE1 --> PRE2
    PRE2 --> INN --> KG --> KG2 --> KG3 --> UPD1 --> UPD2
```

**步骤2：测量z = 10.91（BMP280在t+100ms，设备仍在向上移动）**

```mermaid
flowchart TD
    subgraph "预测（现在有了速度！）"
        PRE1["x̂_pred = A * x̂<br/>= [1, 0.05; 0, 1] * [10.392, 0.0034]^T<br/>= [10.392 + 0.05*0.0034, 0.0034]^T<br/>= [10.3922, 0.0034]^T"]
    end

    subgraph "新息"
        INN["z - H*x̂ = 10.91 - 10.392 = 0.518<br/>仍然很大的新息<br/>（速度估计仍然偏低）"]
    end

    subgraph "更新"
        UPD1["h_new ≈ 10.48, v_new ≈ 0.008"]
        UPD2["速度在上升！<br/>每次测量说'比预期高'<br/>都会推高v的估计"]
    end
```

**大约20步（1秒）后，如果设备保持0.5米/秒向上：**

```
真实速度：v = 0.5 米/秒
估计速度：v̂ ≈ 0.45 米/秒  （正在收敛！）
速度估计误差：~10% （并且在缩小）

滤波需要~1-2秒来"锁定"速度。
这是收敛时间 — 取决于Q_vv和R。
```

```mermaid
flowchart LR
    subgraph "速度收敛"
        C1["v̂ = 0 @ t=0"] --> C2["v̂ = 0.1 @ t=0.5秒"] --> C3["v̂ = 0.3 @ t=1.0秒"] --> C4["v̂ = 0.45 @ t=1.5秒"] --> C5["v̂ = 0.49 @ t=2.0秒"]
    end
```

---

## §2.7 C语言实现

### 头文件：`IMU/kf_2d.h`

```c
#ifndef KF_2D_H
#define KF_2D_H

typedef struct {
    float x[2];     /* 状态：[高度（米），速度（米/秒）] */
    float P[4];     /* 协方差（按行存储的2×2矩阵） */
    float A[4];     /* 状态转移：[1, dt; 0, 1] */
    float H[2];     /* 测量矩阵：[1, 0] */
    float Q[4];     /* 过程噪声：[Q_hh, 0; 0, Q_vv] */
    float R;        /* 测量噪声（1个测量的标量） */
    float dt;       /* 时间步长（秒） */
} kf_2d_t;

void kf_2d_init(kf_2d_t *kf, float alt0, float dt,
                float q_alt, float q_vel, float r);
void kf_2d_predict(kf_2d_t *kf);
void kf_2d_update(kf_2d_t *kf, float z);
void kf_2d_get_state(const kf_2d_t *kf, float *h, float *v);

#endif
```

### 实现：`IMU/kf_2d.c`

```c
#include "kf_2d.h"

void kf_2d_init(kf_2d_t *kf, float alt0, float dt,
                float q_alt, float q_vel, float r)
{
    /* 状态：从第一个高度测量开始，猜测v=0 */
    kf->x[0] = alt0;
    kf->x[1] = 0.0f;

    /* 协方差：很高的初始不确定性 */
    kf->P[0] = 1.0f; kf->P[1] = 0.0f;
    kf->P[2] = 0.0f; kf->P[3] = 1.0f;

    /* 状态转移矩阵A */
    kf->A[0] = 1.0f; kf->A[1] = dt;
    kf->A[2] = 0.0f; kf->A[3] = 1.0f;

    /* 测量矩阵H */
    kf->H[0] = 1.0f; kf->H[1] = 0.0f;

    /* 过程噪声Q（对角矩阵 — 过程中无相关性） */
    kf->Q[0] = q_alt; kf->Q[1] = 0.0f;
    kf->Q[2] = 0.0f; kf->Q[3] = q_vel;

    /* 测量噪声 */
    kf->R = r;

    kf->dt = dt;
}

void kf_2d_predict(kf_2d_t *kf)
{
    float a00 = kf->A[0], a01 = kf->A[1];
    float a10 = kf->A[2], a11 = kf->A[3];
    float p00 = kf->P[0], p01 = kf->P[1];
    float p10 = kf->P[2], p11 = kf->P[3];

    /* --- 方程1：x = A * x --- */
    float x0_new = a00 * kf->x[0] + a01 * kf->x[1]; /* h + v*dt */
    float x1_new = a10 * kf->x[0] + a11 * kf->x[1]; /* v        */
    kf->x[0] = x0_new;
    kf->x[1] = x1_new;

    /* --- 方程2：P = A * P * A^T + Q --- */
    /* 第一步：temp = A * P */
    float t00 = a00 * p00 + a01 * p10;
    float t01 = a00 * p01 + a01 * p11;
    float t10 = a10 * p00 + a11 * p10;
    float t11 = a10 * p01 + a11 * p11;

    /* 第二步：P = temp * A^T，然后加上Q */
    /* A^T = [a00, a10; a01, a11] */
    kf->P[0] = t00 * a00 + t01 * a01 + kf->Q[0];
    kf->P[1] = t00 * a10 + t01 * a11 + kf->Q[1];
    kf->P[2] = t10 * a00 + t11 * a01 + kf->Q[2];
    kf->P[3] = t10 * a10 + t11 * a11 + kf->Q[3];
}

void kf_2d_update(kf_2d_t *kf, float z)
{
    float h0 = kf->H[0], h1 = kf->H[1];
    float p00 = kf->P[0], p01 = kf->P[1];
    float p10 = kf->P[2], p11 = kf->P[3];

    /* --- 方程3：卡尔曼增益 --- */
    /* 新息协方差 S = H*P*H^T + R （标量，因为H是1×2） */
    /* H*P = [h0*p00 + h1*p10,  h0*p01 + h1*p11] */
    /* S = (H*P)*H^T + R = (h0*p00+h1*p10)*h0 + (h0*p01+h1*p11)*h1 + R */
    float hp0 = h0 * p00 + h1 * p10;
    float hp1 = h0 * p01 + h1 * p11;
    float S = hp0 * h0 + hp1 * h1 + kf->R;

    /* K = P * H^T / S  （2×1向量） */
    /* P*H^T = [p00*h0 + p01*h1,  p10*h0 + p11*h1]^T */
    float K0 = (p00 * h0 + p01 * h1) / S;
    float K1 = (p10 * h0 + p11 * h1) / S;

    /* --- 方程4：状态更新 --- */
    /* 新息 y = z - H*x */
    float y = z - (h0 * kf->x[0] + h1 * kf->x[1]);
    kf->x[0] += K0 * y;
    kf->x[1] += K1 * y;

    /* --- 方程5：协方差更新 --- */
    /* P = (I - K*H) * P */
    float ikh00 = 1.0f - K0 * h0;
    float ikh01 = -K0 * h1;
    float ikh10 = -K1 * h0;
    float ikh11 = 1.0f - K1 * h1;

    float p00_new = ikh00 * p00 + ikh01 * p10;
    float p01_new = ikh00 * p01 + ikh01 * p11;
    float p10_new = ikh10 * p00 + ikh11 * p10;
    float p11_new = ikh10 * p01 + ikh11 * p11;

    kf->P[0] = p00_new;
    kf->P[1] = p01_new;
    kf->P[2] = p10_new;
    kf->P[3] = p11_new;
}
```

### 代码架构

```mermaid
flowchart TD
    subgraph "数据流"
        BMP["BMP280传感器<br/>z = 高度"] --> UPDATE["kf_2d_update(&kf, z)"]
        TIMER["定时器 / SysTick<br/>50毫秒间隔"] --> PREDICT["kf_2d_predict(&kf)"]
        PREDICT --> STATE["kf.x = [h, v]"]
        UPDATE --> STATE
        STATE --> SERIAL["printf: h_filtered, v_estimated"]
    end

    subgraph "调用序列（50毫秒循环）"
        S1["1. kf_2d_predict()    ← 向前传播状态"]
        S2["2. 读取BMP280"]
        S3["3. kf_2d_update(z)    ← 用测量值修正"]
        S4["4. kf_2d_get_state()  ← 读取滤波结果"]
    end
```

### 主循环集成

```c
#include "kf_2d.h"

/* 全局变量 */
static kf_2d_t kf;

int main(void)
{
    /* ... 系统初始化 ... */

    /* 获取第一个读数用于初始化 */
    bmp280_read_pressure_temperature(&pres_raw, &temp_raw);
    float first_alt = altitude_abs((float)pres_raw / 100.0f);

    /* 初始化二维KF：
     *   dt = 0.05秒（50毫秒）
     *   Q_alt = 0.0001, Q_vel = 0.001
     *   R = 5.0
     */
    kf_2d_init(&kf, first_alt, 0.05f, 0.0001f, 0.001f, 5.0f);

    while (1)
    {
        /* 步骤1：向前预测时间 */
        kf_2d_predict(&kf);

        /* 步骤2：读取传感器 */
        bmp280_read_pressure_temperature(&pres_raw, &temp_raw);
        float abs_alt = altitude_abs((float)pres_raw / 100.0f);

        /* 步骤3：用测量值更新 */
        kf_2d_update(&kf, abs_alt);

        /* 步骤4：获取结果 */
        float h_filt, v_est;
        kf_2d_get_state(&kf, &h_filt, &v_est);

        printf("h=%.2f v=%.3f\n", h_filt, v_est);
        delay_1ms(50);
    }
}
```

---

## §2.8 比较1D与2D性能

```mermaid
flowchart TD
    subgraph "测试：设备以0.5米/秒向上移动50厘米，然后停止"
        subgraph "一维KF响应"
            D1["t=0.0秒: h=0.00米 ← 静止"]
            D1a["t=0.5秒: h=0.15米 ← 滞后（应为~0.25米）"]
            D1b["t=1.0秒: h=0.35米 ← 仍滞后"]
            D1c["t=1.5秒: h=0.48米 ← 赶上"]
            D1d["t=2.0秒: h=0.49米 ← 差不多"]
        end

        subgraph "二维KF响应"
            D2["t=0.0秒: h=0.00米, v=0.00 ← 静止"]
            D2a["t=0.5秒: h=0.22米, v=0.38 ← 估计速度"]
            D2b["t=1.0秒: h=0.47米, v=0.48 ← 跟踪良好"]
            D2c["t=1.5秒: h=0.50米, v=0.02 ← 收敛，停止"]
        end
    end

    subgraph "结果"
        R["二维KF跟踪移动时滞后约2倍<br/>因为它估计速度并预测位置。<br/>一维KF只有在测量显示变化后才反应。"]
    end

    D1c --> R
    D2b --> R
```

| 指标 | 一维KF | 二维KF | 改进 |
|------|--------|--------|------|
| 运动期间滞后（0.5米/秒） | ~0.3秒 | ~0.1秒 | **3倍更好** |
| 静止状态噪声 | ±0.03米 | ±0.04米 | 相似 |
| 速度信息 | 无 | v ± 0.02 米/秒 | **新能力** |
| 预测下一个位置 | 不能 | 可以（h_pred = h + v*dt） | **新能力** |
| 每步CPU时间 | ~5次浮点运算 | ~40次浮点运算 | 8倍（仍然很少） |

---

**阶段2的关键要点：**

> 添加速度作为第二个状态变量显著提高了移动对象的跟踪能力。卡尔曼滤波**仅通过高度测量就自动估计速度**，这是通过协方差矩阵P实现的。P中的非对角元素P_hv表示"高度和速度误差之间的关联" — 它由物理模型（A矩阵）产生，并被测量用来间接修正速度。

**仍缺少的：** 我们估计速度，但无法**输入**实际的加速度数据。BMI323加速度计可以直接告诉我们速度变化，但我们的模型没有使用它的方法。这是阶段3。

**[下一阶段：阶段3 — 带控制输入的卡尔曼滤波 →](03-kalman-filter-with-control-input.md)**