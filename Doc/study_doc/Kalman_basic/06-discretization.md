# 连续状态方程离散化：让MCU理解连续世界

> **适用人群：** 嵌入式工程师、控制理论学习者、卡尔曼滤波学习者
>
> **前置要求：** 状态空间模型、矩阵指数（概念层面）
>
> **学习目标：** 掌握将连续时间状态方程转换为离散时间方程的方法，理解为什么MCU必须离散化

---

## 一、为什么MCU里必须离散化

### 1.1 连续时间 vs 离散时间

```
连续时间（物理世界）：
    ẋ(t) = A·x(t) + B·u(t)
    时间 t 是连续的实数
    每一个无穷小的时间 dt 都有一个状态值

离散时间（MCU世界）：
    x(k+1) = A_d·x(k) + B_d·u(k)
    时间 k 是整数步数
    只在采样时刻 t = k×Δt 有状态值
```

### 1.2 MCU的局限

```
MCU（如GD32F303）的工作方式：
    1. 读取传感器 → 获得当前观测
    2. 执行一次计算 → 更新状态估计
    3. 输出控制量
    4. 等待下一个采样时刻
    5. 重复

    MCU不能处理"连续时间"——它只能在离散的时刻进行计算
    采样周期 Δt = 1/f_sampling（如 100Hz → Δt = 0.01s）
```

### 1.3 离散化的目标

```
找到离散时间矩阵 A_d 和 B_d，使得：

    x(t + Δt) = A_d·x(t) + B_d·u(t)

是连续方程 ẋ = Ax + Bu 在时间步 Δt 上的精确（或近似）解。
```

---

## 二、前向欧拉法（Forward Euler）

### 2.1 基本思想

用**前向差分**近似导数：

```
ẋ ≈ (x(k+1) - x(k)) / Δt

代入连续方程：
(x(k+1) - x(k)) / Δt = A·x(k) + B·u(k)

整理：
x(k+1) = x(k) + Δt·(A·x(k) + B·u(k))
        = (I + A·Δt)·x(k) + (B·Δt)·u(k)

因此：
A_d = I + A·Δt
B_d = B·Δt
```

### 2.2 数值示例：RC滤波器

```
连续方程：ẋ = -10x + 10u（τ = 0.1s）
Δt = 0.01s（100Hz采样）

前向欧拉：
A_d = 1 + (-10)×0.01 = 1 - 0.1 = 0.9
B_d = 10 × 0.01 = 0.1

离散方程：x(k+1) = 0.9·x(k) + 0.1·u(k)

特征值 λ = 0.9（|λ| < 1，稳定）
```

### 2.3 稳定性条件

```
前向欧拉要求 |I + A·Δt| 的特征值在单位圆内

对于一阶系统（A = a）：
    λ_d = 1 + a·Δt
    稳定性条件：|1 + a·Δt| < 1
    → -2 < a·Δt < 0
    → Δt < 2/|a| = 2τ

如果 Δt 太大，系统会不稳定！
```

### 2.4 优缺点

| 优点 | 缺点 |
|------|------|
| 实现最简单 | 精度最低（一阶近似） |
| 计算量最小 | 稳定性条件严格 |
| 直觉清晰 | 可能引入人为不稳定 |

---

## 三、后向欧拉法（Backward Euler）

### 3.1 基本思想

用**后向差分**近似导数：

```
ẋ ≈ (x(k+1) - x(k)) / Δt

但在右端使用 x(k+1) 而不是 x(k)：
(x(k+1) - x(k)) / Δt = A·x(k+1) + B·u(k+1)

整理：
x(k+1) - x(k) = Δt·A·x(k+1) + Δt·B·u(k+1)
(I - Δt·A)·x(k+1) = x(k) + Δt·B·u(k+1)
x(k+1) = (I - Δt·A)⁻¹·x(k) + (I - Δt·A)⁻¹·Δt·B·u(k+1)

因此：
A_d = (I - A·Δt)⁻¹
B_d = (I - A·Δt)⁻¹·B·Δt
```

### 3.2 数值示例：RC滤波器

```
A = -10, B = 10, Δt = 0.01s

A_d = (1 - (-10)×0.01)⁻¹ = (1 + 0.1)⁻¹ = 1/1.1 ≈ 0.9091
B_d = 0.9091 × 10 × 0.01 ≈ 0.0909

离散方程：x(k+1) = 0.9091·x(k) + 0.0909·u(k)
```

### 3.3 优缺点

| 优点 | 缺点 |
|------|------|
| 无条件稳定（对稳定系统） | 需要矩阵求逆 |
| 数值稳定性好 | 计算量比前向欧拉大 |
| 适合 stiff 系统 | 仍然只有一阶精度 |

---

## 四、双线性变换（Tustin / Bilinear Transformation）

### 4.1 基本思想

双线性变换使用**梯形积分**近似，是前向和后向欧拉的折中：

```
ẋ ≈ (x(k+1) - x(k)) / Δt
x ≈ (x(k+1) + x(k)) / 2     ← 取两端的平均值

代入连续方程：
(x(k+1) - x(k)) / Δt = A·(x(k+1) + x(k))/2 + B·(u(k+1) + u(k))/2

整理：
x(k+1) = (I - A·Δt/2)⁻¹·(I + A·Δt/2)·x(k)
        + (I - A·Δt/2)⁻¹·B·Δt/2·(u(k+1) + u(k))

因此：
A_d = (I - A·Δt/2)⁻¹·(I + A·Δt/2)
B_d = (I - A·Δt/2)⁻¹·B·Δt/2
```

### 4.2 数值示例：RC滤波器

```
A = -10, B = 10, Δt = 0.01s

I - A·Δt/2 = 1 - (-10)×0.005 = 1.05
I + A·Δt/2 = 1 + (-10)×0.005 = 0.95

A_d = 0.95/1.05 ≈ 0.9048
B_d = (1/1.05) × 10 × 0.005 ≈ 0.04762
    × 2（因为是(u(k+1)+u(k))/2）≈ 0.09524

实际使用时，通常把 u(k+1) 吸收到 B 中：
B_d = (I - A·Δt/2)⁻¹·B·Δt/2（对u(k)的系数）
再加上对u(k+1)的相同系数

简化版本（假设u(k+1)≈u(k)）：
A_d ≈ 0.9048
B_d ≈ 0.0952
```

### 4.3 频率畸变

```
双线性变换的一个特性：频率畸变（Frequency Warping）

连续频率 ω 与离散频率 ω_d 的关系：
ω_d = (2/Δt) × arctan(ω·Δt/2)

在低频（ω << 1/Δt）时，ω_d ≈ ω（近似准确）
在高频（ω → 1/Δt）时，ω_d → π/Δt（被压缩到奈奎斯特频率）

→ 双线性变换会"压缩"高频响应
```

### 4.4 优缺点

| 优点 | 缺点 |
|------|------|
| 二阶精度（比欧拉法高） | 需要矩阵求逆 |
| 无条件稳定 | 频率畸变 |
| 保持稳定性 | 实现稍复杂 |
| 最常用的离散化方法 | — |

---

## 五、零阶保持器（ZOH, Zero-Order Hold）

### 5.1 基本思想

ZOH假设输入 u(t) 在一个采样周期内**保持不变**：

```
u(t) = u(k)  对于 t ∈ [kΔt, (k+1)Δt)

在这种假设下，连续方程有**精确解**：

x(t+Δt) = e^(A·Δt)·x(t) + (∫₀^Δt e^(A·τ) dτ)·B·u(t)

因此：
A_d = e^(A·Δt)           ← 矩阵指数
B_d = A⁻¹·(e^(A·Δt) - I)·B   （当 A 可逆时）
    = (∫₀^Δt e^(A·τ) dτ)·B
```

### 5.2 矩阵指数 e^(A·Δt)

```
矩阵指数是标量指数函数的矩阵推广：

e^(A·Δt) = I + A·Δt + (A·Δt)²/2! + (A·Δt)³/3! + ...

这是精确离散化的核心。

计算方法：
1. 级数展开（简单但可能慢）
2. 对角化：e^(A·Δt) = V·diag(e^(λᵢ·Δt))·V⁻¹
3. Padé 近似
4. C语言数学库函数
```

### 5.3 数值示例：RC滤波器

```
A = -10, Δt = 0.01s

A_d = e^(-10×0.01) = e^(-0.1) ≈ 0.904837

B_d = A⁻¹·(A_d - I)·B
    = (-1/10)·(0.904837 - 1)·10
    = (-0.1)·(-0.095163)·10
    ≈ 0.095163

离散方程：x(k+1) = 0.904837·x(k) + 0.095163·u(k)
```

### 5.4 对比各方法

```
精确值 A_d = e^(-0.1) ≈ 0.904837

前向欧拉：A_d = 0.900000   （误差 -0.53%）
后向欧拉：A_d = 0.909091   （误差 +0.47%）
双线性：  A_d = 0.904762   （误差 -0.008%）
ZOH：    A_d = 0.904837   （精确！）

精度排序：ZOH > 双线性 > 后向欧拉 > 前向欧拉
```

### 5.5 为什么ZOH最适合嵌入式

```
1. 精确：在ZOH假设下是精确解，没有近似误差
2. 适合ADC：ADC采样本身就是零阶保持
3. 适合PWM：PWM输出就是一个零阶保持器
4. 计算可行：GD32F303的FPU可以计算矩阵指数
```

---

## 六、F矩阵如何得到：完整推导

### 6.1 从连续到离散的数学推导

```
连续状态方程：ẋ(t) = A·x(t) + B·u(t)

在时间区间 [t, t+Δt] 上积分：
x(t+Δt) = x(t) + ∫ₜ^(t+Δt) [A·x(τ) + B·u(τ)] dτ

使用积分因子法：
令 z(t) = e^(-A·t)·x(t)

dz/dt = -A·e^(-A·t)·x(t) + e^(-A·t)·ẋ(t)
       = -A·e^(-A·t)·x(t) + e^(-A·t)·(A·x(t) + B·u(t))
       = e^(-A·t)·B·u(t)

积分：
z(t+Δt) - z(t) = ∫ₜ^(t+Δt) e^(-A·τ)·B·u(τ) dτ

代回 x = e^(A·t)·z：
e^(-A·(t+Δt))·x(t+Δt) - e^(-A·t)·x(t) = ∫ₜ^(t+Δt) e^(-A·τ)·B·u(τ) dτ

两边乘 e^(A·(t+Δt))：
x(t+Δt) = e^(A·Δt)·x(t) + ∫ₜ^(t+Δt) e^(A·(t+Δt-τ))·B·u(τ) dτ
```

### 6.2 ZOH假设下的简化

```
假设 u(τ) = u(k)（常数）在 [kΔt, (k+1)Δt) 上：

x((k+1)Δt) = e^(A·Δt)·x(kΔt) + [∫₀^Δt e^(A·τ) dτ]·B·u(kΔt)

令 t = kΔt：

x(k+1) = A_d·x(k) + B_d·u(k)

其中：
A_d = e^(A·Δt)
B_d = [∫₀^Δt e^(A·τ) dτ]·B
```

### 6.3 B_d的计算

```
当 A 可逆时：
∫₀^Δt e^(A·τ) dτ = A⁻¹·(e^(A·Δt) - I)

因此：
B_d = A⁻¹·(e^(A·Δt) - I)·B

当 A 不可逆时（如纯积分器 A=0）：
∫₀^Δt e^(0·τ) dτ = ∫₀^Δt I dτ = Δt·I

B_d = Δt·B
```

---

## 七、完整离散化代码实现

### 7.1 矩阵指数计算（Padé近似）

```c
#define MAT_SIZE 4

// 矩阵加法
void mat_add(float C[][MAT_SIZE], float A[][MAT_SIZE],
             float B[][MAT_SIZE], int n) {
    for (int i = 0; i < n; i++)
        for (int j = 0; j < n; j++)
            C[i][j] = A[i][j] + B[i][j];
}

// 矩阵减法
void mat_sub(float C[][MAT_SIZE], float A[][MAT_SIZE],
             float B[][MAT_SIZE], int n) {
    for (int i = 0; i < n; i++)
        for (int j = 0; j < n; j++)
            C[i][j] = A[i][j] - B[i][j];
}

// 矩阵乘法
void mat_mul(float C[][MAT_SIZE], float A[][MAT_SIZE],
             float B[][MAT_SIZE], int n) {
    float temp[MAT_SIZE][MAT_SIZE] = {0};
    for (int i = 0; i < n; i++)
        for (int j = 0; j < n; j++)
            for (int k = 0; k < n; k++)
                temp[i][j] += A[i][k] * B[k][j];
    for (int i = 0; i < n; i++)
        for (int j = 0; j < n; j++)
            C[i][j] = temp[i][j];
}

// 矩阵数乘
void mat_scale(float C[][MAT_SIZE], float A[][MAT_SIZE],
               float s, int n) {
    for (int i = 0; i < n; i++)
        for (int j = 0; j < n; j++)
            C[i][j] = A[i][j] * s;
}

// 单位矩阵
void mat_identity(float I[][MAT_SIZE], int n) {
    for (int i = 0; i < n; i++)
        for (int j = 0; j < n; j++)
            I[i][j] = (i == j) ? 1.0f : 0.0f;
}

// 矩阵指数 e^(A·dt) 的Padé近似（1阶：前向欧拉）
void matrix_exp_euler(float Ad[][MAT_SIZE], float A[][MAT_SIZE],
                      float dt, int n) {
    float I[MAT_SIZE][MAT_SIZE];
    mat_identity(I, n);

    // A_d = I + A·dt
    for (int i = 0; i < n; i++)
        for (int j = 0; j < n; j++)
            Ad[i][j] = I[i][j] + A[i][j] * dt;
}

// 矩阵指数 e^(A·dt) 的Padé近似（3阶）
void matrix_exp_pade3(float Ad[][MAT_SIZE], float A[][MAT_SIZE],
                      float dt, int n) {
    float I[MAT_SIZE][MAT_SIZE];
    mat_identity(I, n);

    float A2[MAT_SIZE][MAT_SIZE], A3[MAT_SIZE][MAT_SIZE];
    mat_mul(A2, A, A, n);
    mat_mul(A3, A2, A, n);

    // Padé(3,3) 近似
    // e^X ≈ (I + X/2 + X²/12 + X³/120) / (I - X/2 + X²/12 - X³/120)
    // 简化为加性形式：
    // e^X ≈ I + X + X²/2 + X³/6 + ...（泰勒展开到3阶）

    float dt2 = dt * dt;
    float dt3 = dt2 * dt;

    for (int i = 0; i < n; i++)
        for (int j = 0; j < n; j++)
            Ad[i][j] = I[i][j]
                      + A[i][j] * dt
                      + A2[i][j] * dt2 / 2.0f
                      + A3[i][j] * dt3 / 6.0f;
}
```

### 7.2 完整离散化函数

```c
// 将连续状态方程离散化（ZOH方法）
void discretize(float Ad[][MAT_SIZE], float Bd[][MAT_SIZE],
                float A[][MAT_SIZE], float B[][MAT_SIZE],
                float dt, int n) {
    // 步骤1：计算 A_d = e^(A·dt)
    matrix_exp_pade3(Ad, A, dt, n);

    // 步骤2：计算 B_d = A⁻¹·(A_d - I)·B
    // 对于小系统，可以用数值积分近似
    // B_d ≈ (I + A·dt/2 + A²·dt²/6)·B·dt
    float I[MAT_SIZE][MAT_SIZE];
    mat_identity(I, n);

    float Ad_minus_I[MAT_SIZE][MAT_SIZE];
    mat_sub(Ad_minus_I, Ad, I, n);

    // 简化：B_d ≈ Ad_minus_I · A⁻¹ · B
    // 当 A 可逆时：B_d = A⁻¹·(A_d - I)·B
    // 这里用近似：B_d ≈ dt·B（当 A 接近零时有效）
    // 更精确的方法需要求 A 的逆

    float A2[MAT_SIZE][MAT_SIZE];
    mat_mul(A2, A, A, n);

    float dt2 = dt * dt;
    for (int i = 0; i < n; i++)
        for (int j = 0; j < n; j++) {
            float sum = 0.0f;
            for (int k = 0; k < n; k++) {
                sum += (I[i][k] + A[i][k] * dt / 2.0f + A2[i][k] * dt2 / 6.0f) * B[k][j];
            }
            Bd[i][j] = sum * dt;
        }
}
```

---

## 八、各方法对比总结

| 方法 | A_d 公式 | 精度 | 稳定性 | 计算量 | 适用场景 |
|------|---------|------|--------|--------|---------|
| 前向欧拉 | I + AΔt | 一阶 | 有条件 | 最小 | 快速原型 |
| 后向欧拉 | (I - AΔt)⁻¹ | 一阶 | 无条件 | 中等 | stiff系统 |
| 双线性 | (I-AΔt/2)⁻¹(I+AΔt/2) | 二阶 | 无条件 | 中等 | 通用 |
| ZOH | e^(AΔt) | 精确 | 无条件 | 较大 | 嵌入式KF |

---

## 九、GD32F303项目中的离散化实例

### 9.1 气压计滤波器离散化

```c
// BMP280气压计低通滤波器
// 连续时间：截止频率 fc = 5Hz
// 采样频率：fs = 100Hz → Δt = 0.01s

typedef struct {
    float a;    // A_d
    float b;    // B_d
    float x;    // 状态
} baro_filter_t;

baro_filter_t baro_filter_init(void) {
    baro_filter_t f;

    // 连续时间：A = -2πfc = -31.4159
    // ZOH离散化：A_d = e^(A·Δt) = e^(-31.4159×0.01) = e^(-0.314159) ≈ 0.7304
    f.a = expf(-2.0f * 3.14159265f * 5.0f * 0.01f);

    // B_d = (A_d - 1) / A = (0.7304 - 1) / (-31.4159) ≈ 0.00858
    // 简化：B_d = 1 - A_d = 0.2696
    f.b = 1.0f - f.a;

    f.x = 0.0f;
    return f;
}

float baro_filter_update(baro_filter_t *f, float z) {
    f->x = f->a * f->x + f->b * z;
    return f->x;
}
```

### 9.2 位置+速度模型离散化

```c
// 连续时间：位置+速度模型
// ẋ = [0, 1; 0, 0]·x + [0; 1]·a
// A = [0, 1; 0, 0], B = [0; 1]

// ZOH离散化：A_d = e^(A·Δt) = [1, Δt; 0, 1]
// B_d = [Δt²/2; Δt]

#define DT 0.01f

float Ad[2][2] = {
    {1.0f, DT},
    {0.0f, 1.0f}
};

float Bd[2] = {0.5f * DT * DT, DT};

// 状态预测
void predict(float x[2], float accel) {
    float x_new[2];
    x_new[0] = Ad[0][0]*x[0] + Ad[0][1]*x[1] + Bd[0]*accel;
    x_new[1] = Ad[1][0]*x[0] + Ad[1][1]*x[1] + Bd[1]*accel;
    x[0] = x_new[0];
    x[1] = x_new[1];
}
```

---

## 十、总结

### 10.1 核心要点

| 方法 | 何时使用 |
|------|---------|
| 前向欧拉 | 快速原型、Δt很小 |
| 后向欧拉 | stiff系统、需要无条件稳定 |
| 双线性 | 通用、频率响应重要 |
| ZOH | 嵌入式KF、ADC/PWM系统 |

### 10.2 F矩阵的物理意义

```
A_d（也叫F矩阵在卡尔曼滤波中）描述了：
"从当前时刻到下一时刻，系统状态如何自然演化"

对于位置+速度模型：
F = [1, Δt; 0, 1]
含义：新位置 = 旧位置 + 速度×时间步长
     新速度 = 旧速度（匀速假设）
```

### 10.3 下一步学习

离散化后的状态方程是卡尔曼滤波器的基础。下一步我们将学习**卡尔曼滤波需要的概率论基础**——理解噪声、不确定性和高斯分布。

**→ 下一章：[卡尔曼滤波需要的概率论基础](07-probability-for-kf.md)**

---

**上一章：** [状态空间模型 →](05-state-space-model.md)
