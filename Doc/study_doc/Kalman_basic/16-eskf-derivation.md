# 误差状态卡尔曼滤波（ESKF）完整推导与工程实现

> **适用人群：** 嵌入式工程师、无人机开发者、惯性导航学习者
>
> **前置要求：** EKF推导、IMU姿态解算、四元数基础、矩阵运算
>
> **学习目标：** 从EKF在IMU积分中的失败出发，完整推导ESKF的每一步数学原理，并给出可直接移植到GD32F303的工程级C实现

---

## 一、为什么需要ESKF：EKF在IMU积分中的困境

### 1.1 EKF直接估计的尝试

我们先尝试用标准EKF直接估计IMU姿态。状态向量定义为：

```
x = [p_x, p_y, p_z, v_x, v_y, v_z, q_w, q_x, q_y, q_z, b_ax, b_ay, b_az, b_gx, b_gy, b_gz]ᵀ

维度：3 + 3 + 4 + 3 + 3 = 16维
```

预测方程（非线性）：

```
p(k+1) = p(k) + v(k)·Δt + ½·R(q)·(a_meas - b_a)·Δt²
v(k+1) = v(k) + R(q)·(a_meas - b_a)·Δt - g·Δt
q(k+1) = q(k) ⊗ exp(½·(ω_meas - b_g)·Δt)
b_a(k+1) = b_a(k)
b_g(k+1) = b_g(k)
```

### 1.2 四元数约束问题

```
四元数必须满足单位约束：||q|| = 1

但EKF更新是加法操作：
    q̂_new = q̂ + K·(z - h(q̂))

加法操作后，||q̂_new|| ≠ 1

解决方法1：每次更新后归一化
    q̂ = q̂ / ||q̂||
    
问题：归一化会改变协方差矩阵的含义
      P矩阵不再准确反映真实的估计不确定性

解决方法2：用修正的协方差更新
    P_new = (I - K·H)·P·(I - K·H)ᵀ + K·R·Kᵀ
    （Joseph形式，数值更稳定）
    
但：这并没有从根本上解决问题
```

### 1.3 数值不稳定的表现

```
实际运行中观察到的问题：

1. 姿态角（Roll/Pitch）在长时间运行后漂移
2. 协方差矩阵P逐渐失去正定性（对角元素变负）
3. 卡尔曼增益K变得不合理（过大或过小）
4. 偶发的"跳变"——状态突然跳到错误值

根本原因：
    EKF假设状态空间是欧几里得空间（Rn）
    但四元数生活在SO(3)流形上
    在流形上做加法是"错误"的操作
```

### 1.4 EKF vs ESKF的本质区别

```
EKF（直接状态估计）：
    估计目标：真实状态 x
    状态空间：Rn（欧几里得空间）
    操作方式：加法 x̂ = x̂ + δx
    问题：四元数不是欧几里得空间的元素

ESKF（误差状态估计）：
    估计目标：误差状态 δx
    误差空间：切空间（始终是Rn）
    操作方式：注入 x̂ = x̂ ⊕ δx
    优点：误差状态始终是向量，可以做加法
```

---

## 二、状态拆分思想（核心）

### 2.1 名义状态与误差状态

```
核心思想：将"真实状态"拆分为两部分

真实状态 x_true = 名义状态 x̂ ⊕ 误差状态 δx

其中：
    x̂（nominal state）：由IMU积分驱动的"最佳猜测"
    δx（error state）：需要通过滤波器估计的小修正量
    ⊕（状态叠加）：特殊的组合操作，不是简单加法
```

### 2.2 形式化定义

```
名义状态 x̂（16维）：
    x̂ = [p̂, v̂, q̂, b̂_a, b̂_g]ᵀ
    
    p̂ ∈ R³：位置
    v̂ ∈ R³：速度
    q̂ ∈ S³：单位四元数（姿态）
    b̂_a ∈ R³：加速度计偏置
    b̂_g ∈ R³：陀螺仪偏置

误差状态 δx（15维）：
    δx = [δp, δv, δθ, δb_a, δb_g]ᵀ
    
    δp ∈ R³：位置误差
    δv ∈ R³：速度误差
    δθ ∈ R³：姿态误差（小角度，3维！不是4维四元数）
    δb_a ∈ R³：加速度计偏置误差
    δb_g ∈ R³：陀螺仪偏置误差

关键：误差状态始终是向量（R15），可以在欧几里得空间中做加法
```

### 2.3 状态叠加操作 ⊕

```
位置和速度：简单加法
    p_true = p̂ + δp
    v_true = v̂ + δv

姿态：乘法更新（不是加法！）
    q_true = q̂ ⊗ δq(δθ)
    
    其中 δq(δθ) 是从轴角表示的小角度四元数：
    δq = [1, δθ_x/2, δθ_y/2, δθ_z/2]ᵀ  （一阶近似）
    
    精确形式：
    δq = [cos(||δθ||/2), sin(||δθ||/2)·δθ/||δθ||]ᵀ

偏置：简单加法
    b_a_true = b̂_a + δb_a
    b_g_true = b̂_g + δb_g
```

### 2.4 为什么误差比状态更"线性"

```
考虑姿态的误差传播：

真实姿态：q_true = q̂ ⊗ δq

误差状态的传播（连续时间）：
    δq̇ = ½·Ω(ω)·δq
    
    其中 Ω(ω) 是角速度的反对称矩阵

当 ||δθ|| 很小时：
    δq ≈ [1, δθ/2]ᵀ
    
    误差传播简化为：
    δθ̇ = -[ω]×·δθ + δω
    
    这是一个线性微分方程！

对比：直接估计 q 的传播
    q̇ = ½·q⊗ω̃    （非线性，因为 q 出现在乘法两侧）

结论：误差状态的线性化比名义状态的线性化好得多
     因为误差是"小量"，高阶项可以忽略
```

---

## 三、名义状态建模（非线性）

### 3.1 连续时间名义状态方程

```
名义状态由IMU测量驱动，不依赖外部观测：

dp̂/dt = v̂
dv̂/dt = R(q̂)·(a_meas - b̂_a) - g
dq̂/dt = ½·q̂ ⊗ ω̃        其中 ω̃ = [0, ω_meas - b̂_g]ᵀ
db̂_a/dt = 0
db̂_g/dt = 0
```

### 3.2 IMU预积分形式

```
IMU预积分（Preintegration）的思想：

在两次外部观测之间，IMU数据不需要逐个积分
只需维护一个预积分量：

从时间 t_i 到 t_j 的预积分：
    Δp_ij = ∫∫ R(t)·(a(t)-b_a) dt dt
    Δv_ij = ∫ R(t)·(a(t)-b_a) dt
    Δq_ij = ∫ ω(t) dt
    
这些预积分量可以在IMU数据到来时实时累加
不需要知道当前的名义状态
```

### 3.3 离散时间名义状态更新

```
IMU以频率 f_imu 运行（如200Hz），Δt = 1/f_imu

离散更新步骤（k → k+1）：

1. 位置更新：
    p̂(k+1) = p̂(k) + v̂(k)·Δt + ½·R(q̂(k))·(a_m(k)-b̂_a(k))·Δt²

2. 速度更新：
    v̂(k+1) = v̂(k) + R(q̂(k))·(a_m(k)-b̂_a(k))·Δt - g·Δt

3. 姿态更新：
    ω̃(k) = [0, ω_m(k) - b̂_g(k)]ᵀ
    δq(k) = exp(½·ω̃(k)·Δt)    四元数指数映射
    q̂(k+1) = q̂(k) ⊗ δq(k)
    
    数值计算：
    θ = ||ω_m(k) - b̂_g(k)||·Δt
    δq = [cos(θ/2), sin(θ/2)·(ω_m(k)-b̂_g(k))/||ω_m(k)-b̂_g(k)||]ᵀ

4. 偏置更新（假设常值）：
    b̂_a(k+1) = b̂_a(k)
    b̂_g(k+1) = b̂_g(k)
```

### 3.4 名义状态流图

```
┌─────────────────────────────────────────────────────────────┐
│                    名义状态更新流图                           │
│                                                             │
│  IMU数据 (a_m, ω_m) ──→ 名义状态方程 ──→ x̂(k+1)          │
│                              │                              │
│                              ▼                              │
│                     ┌────────────────┐                      │
│                     │ dp̂/dt = v̂     │                      │
│                     │ dv̂/dt = R·a-g │                      │
│                     │ dq̂/dt = ½q⊗ω  │                      │
│                     │ db̂/dt = 0     │                      │
│                     └────────────────┘                      │
│                              │                              │
│                              ▼                              │
│                     x̂(k+1) 直接输出                       │
│                     （不依赖滤波器！）                       │
└─────────────────────────────────────────────────────────────┘
```

---

## 四、误差状态定义（重点）

### 4.1 误差状态向量

```
误差状态（15维）：

δx = [δp, δv, δθ, δb_a, δb_g]ᵀ

    δp ∈ R³   位置误差：  δp = p_true - p̂
    δv ∈ R³   速度误差：  δv = v_true - v̂
    δθ ∈ R³   姿态误差：  小角度（轴角表示）
    δb_a ∈ R³ 加速度偏置误差
    δb_g ∈ R³ 陀螺仪偏置误差

为什么姿态误差是3维而不是4维？
    因为四元数有3个自由度（SO(3)是3维流形）
    用小角度向量 δθ ∈ R³ 表示姿态误差
    避免了四元数的冗余参数和约束问题
```

### 4.2 小角度近似的数学基础

```
SO(3)上的误差表示：

真实姿态：q_true = q̂ ⊗ δq(δθ)

δq(δθ) 的精确形式：
    δq = [cos(||δθ||/2), sin(||δθ||/2)·δθ/||δθ||]ᵀ

当 ||δθ|| << 1（小角度）时：
    cos(||δθ||/2) ≈ 1
    sin(||δθ||/2)/||δθ|| ≈ 1/2

一阶近似：
    δq ≈ [1, δθ_x/2, δθ_y/2, δθ_z/2]ᵀ

这个近似的精度：
    误差量级 = O(||δθ||³)
    对于 ||δθ|| < 0.1 rad（约5.7°），误差 < 0.001
    
在实际系统中，ESKF运行频率足够高（100-1000Hz）
使得 ||δθ|| 始终保持在小角度范围内
```

### 4.3 误差状态的线性化优势

```
关键洞察：误差状态δθ的传播方程是线性的

推导：
    q_true = q̂ ⊗ δq
    
    对时间求导：
    dq_true/dt = dq̂/dt ⊗ δq + q̂ ⊗ dδq/dt
    
    代入名义状态方程 dq̂/dt = ½·q̂⊗ω̃_nom：
    dq_true/dt = ½·q̂⊗ω̃_nom⊗δq + q̂ ⊗ dδq/dt
    
    真实动力学：dq_true/dt = ½·q_true⊗ω̃_true
    代入 q_true = q̂⊗δq：
    dq_true/dt = ½·q̂⊗δq⊗ω̃_true
    
    比较两式：
    ½·q̂⊗ω̃_nom⊗δq + q̂ ⊗ dδq/dt = ½·q̂⊗δq⊗ω̃_true
    
    左乘 q̂⁻¹：
    ½·ω̃_nom⊗δq + dδq/dt = ½·δq⊗ω̃_true
    
    整理：
    dδq/dt = ½·(δq⊗ω̃_true - ω̃_nom⊗δq)
    
    这仍然是非线性的（因为δq出现在乘法中）

但是！当 δq ≈ [1, δθ/2] 时，可以证明：
    dδθ/dt ≈ -[ω_nom]×·δθ + δω
    
    其中 δω = ω_true - ω_nom = -(b_g_true - b̂_g) = -δb_g
    
    这是一个线性方程！

对比直接估计q：
    dq/dt = ½·q⊗ω̃    （非线性，q在乘法两侧）

结论：在误差状态空间中，姿态误差的传播是线性的
     这是ESKF的核心优势
```

---

## 五、误差状态动力学推导

### 5.1 位置误差传播

```
真实位置：p_true = p̂ + δp
名义位置：dp̂/dt = v̂
真实位置：dp_true/dt = v_true = v̂ + δv

误差传播：
    d(δp)/dt = dp_true/dt - dp̂/dt = (v̂ + δv) - v̂ = δv

结果：
    δṗ = δv

这是精确的（无近似）
```

### 5.2 速度误差传播

```
真实速度：v_true = v̂ + δv
名义加速度：dv̂/dt = R(q̂)·(a_m - b̂_a) - g
真实加速度：dv_true/dt = R(q_true)·(a_true - b_a_true) - g

误差传播：
    d(δv)/dt = dv_true/dt - dv̂/dt
              = R(q_true)·(a_true - b_a_true) - R(q̂)·(a_m - b̂_a)

展开 R(q_true)：
    R(q_true) = R(q̂ ⊗ δq) = R(q̂)·R(δq)
    
    对于小角度 δθ：
    R(δq) ≈ I - [δθ]×
    
    所以：
    R(q_true) ≈ R(q̂)·(I - [δθ]×) = R(q̂) - R(q̂)·[δθ]×

代入：
    d(δv)/dt = (R(q̂) - R(q̂)·[δθ]×)·(a_true - b_a_true) - R(q̂)·(a_m - b̂_a)
    
    注意 a_m = a_true + n_a（加速度计测量含噪声）
    且 b_a_true = b̂_a + δb_a
    
    a_true - b_a_true = (a_m - n_a) - (b̂_a + δb_a) = (a_m - b̂_a) - n_a - δb_a
    
    令 a_nom = a_m - b̂_a（名义加速度）：
    d(δv)/dt = (R(q̂) - R(q̂)·[δθ]×)·(a_nom - n_a - δb_a) - R(q̂)·a_nom
    
    展开：
    = R(q̂)·a_nom - R(q̂)·[δθ]×·a_nom - R(q̂)·n_a - R(q̂)·δb_a - R(q̂)·a_nom
    
    简化：
    = -R(q̂)·[δθ]×·a_nom - R(q̂)·n_a - R(q̂)·δb_a
    
    利用 [δθ]×·a_nom = -[a_nom]×·δθ：
    = R(q̂)·[a_nom]×·δθ - R(q̂)·δb_a - R(q̂)·n_a

最终结果：
    δv̇ = R(q̂)·[a_nom]×·δθ - R(q̂)·δb_a - R(q̂)·n_a
    
    其中：
    [a_nom]× = a_nom 的反对称矩阵（叉积矩阵）
    a_nom = a_m - b̂_a（名义加速度）
```

### 5.3 姿态误差传播

```
从第4.3节的推导：

dδθ/dt = -[ω_nom]×·δθ - δb_g - n_g

其中：
    ω_nom = ω_m - b̂_g（名义角速度）
    δb_g = b_g_true - b̂_g（陀螺仪偏置误差）
    n_g = 陀螺仪测量噪声

这是线性方程！
```

### 5.4 偏置误差传播

```
假设偏置是随机游走：

db_a_true/dt = n_ba    （偏置的驱动噪声）
db̂_a/dt = 0            （名义偏置不变）

误差传播：
    d(δb_a)/dt = db_a_true/dt - db̂_a/dt = n_ba

同理：
    d(δb_g)/dt = n_bg
```

### 5.5 完整误差状态动力学

```
将所有方程组合：

d/dt [δp]     [0    I    0      0      0  ] [δp]     [0     ]
     [δv]   = [0    0  -R[a]×  -R     0  ] [δv]   + [-R    ] n_a
     [δθ]     [0    0  -[ω]×    0    -I  ] [δθ]   + [0     ] n_g
     [δb_a]   [0    0    0      0      0  ] [δb_a]   [I     ] n_ba
     [δb_g]   [0    0    0      0      0  ] [δb_g]   [0     ] n_bg

简写：
    δẋ = F·δx + G·w

其中 F 是 15×15 状态转移矩阵，G 是 15×9 噪声映射矩阵
```

### 5.6 F矩阵逐元素解释

```
F矩阵（15×15）：

F = ┌                                                   ┐
    │ 0₃ₓ₃    I₃      0₃ₓ₃       0₃ₓ₃       0₃ₓ₃      │  δp 行
    │ 0₃ₓ₃    0₃ₓ₃  -R·[a_nom]×  -R₃ₓ₃      0₃ₓ₃      │  δv 行
    │ 0₃ₓ₃    0₃ₓ₃   -[ω_nom]×    0₃ₓ₃     -I₃        │  δθ 行
    │ 0₃ₓ₃    0₃ₓ₃    0₃ₓ₃       0₃ₓ₃       0₃ₓ₃      │  δb_a行
    │ 0₃ₓ₃    0₃ₓ₃    0₃ₓ₃       0₃ₓ₃       0₃ₓ₃      │  δb_g行
    └                                                   ┘

逐行解释：

第1行（δp）：δṗ = δv
    δp 的变化率 = δv
    对应：F[0:3, 3:6] = I₃

第2行（δv）：δv̇ = R·[a_nom]×·δθ - R·δb_a
    速度误差受两方面影响：
    1. 姿态误差 δθ 导致加速度投影错误：-R·[a_nom]×·δθ = R·[a_nom]×·δθ（注意符号）
    2. 偏置误差 δb_a 导致加速度测量错误：-R·δb_a
    对应：F[3:6, 6:9] = -R·[a_nom]×, F[3:6, 9:12] = -R

第3行（δθ）：δθ̇ = -[ω_nom]×·δθ - δb_g
    姿态误差受两方面影响：
    1. 当前姿态误差在角速度作用下的旋转：-[ω_nom]×·δθ
    2. 陀螺仪偏置误差导致角速度测量错误：-δb_g
    对应：F[6:9, 6:9] = -[ω_nom]×, F[6:9, 12:15] = -I₃

第4-5行（δb_a, δb_g）：偏置是随机游走，导数为0
    F[9:15, :] = 0₆ₓ₁₅
```

---

## 六、离散化过程

### 6.1 为什么必须离散化

```
误差状态动力学是连续时间方程：
    δẋ = F·δx + G·w

但IMU数据和滤波器更新都是离散的
需要将连续系统转换为离散系统：
    δx(k+1) = Fd·δx(k) + Gd·w(k)
```

### 6.2 精确离散化

```
精确离散化：Fd = exp(F·Δt)

矩阵指数的计算：
    exp(F·Δt) = I + F·Δt + (F·Δt)²/2! + (F·Δt)³/3! + ...

对于小 Δt（如Δt = 0.005s），高阶项快速衰减
通常取前几项即可达到足够精度
```

### 6.3 工程近似方法

```
方法1：一阶近似（最简单）
    Fd ≈ I + F·Δt
    Gd ≈ G·Δt
    
    适用：Δt 很小，F·Δt << 1

方法2：二阶近似（推荐）
    Fd ≈ I + F·Δt + (F·Δt)²/2
    Gd ≈ (I + F·Δt/2)·G·Δt

方法3：分块计算（最精确）
    由于F矩阵的稀疏结构，可以分块计算指数
    
    位置-速度块：
    F_pv = [0, I; 0, 0]
    exp(F_pv·Δt) = [I, Δt·I; 0, I]
    
    速度-姿态块：
    F_vθ = -R·[a_nom]×
    exp(F_vθ·Δt) 需要数值计算
    
    姿态块：
    F_θθ = -[ω_nom]×
    exp(F_θθ·Δt) = I - sin(||ω||·Δt)/||ω||·[ω]× + (1-cos(||ω||·Δt))/||ω||²·[ω]×²
```

### 6.4 本项目使用的离散化

```
对于 GD32F303（120MHz Cortex-M4F），Δt = 5ms（200Hz）

使用一阶近似：
    Fd = I₁₅ + F·Δt
    
    这已经足够精确，因为：
    1. ||F·Δt|| < 0.1（对于合理的IMU数据）
    2. 二阶项量级 < 0.005，可以忽略
    3. 计算量最小，适合嵌入式
```

---

## 七、预测步骤（Propagation）

### 7.1 双轨更新架构

```
ESKF的核心是"双轨"更新：

┌─────────────────────────────────────────────────────────────┐
│                                                             │
│  IMU数据 ──→ 名义状态更新（非线性积分）──→ x̂(k+1)         │
│       │                                                     │
│       └──→ 误差状态预测（线性卡尔曼传播）──→ δx⁻(k+1), P⁻  │
│                                                             │
│  两轨独立运行，只在"注入"步骤耦合                           │
└─────────────────────────────────────────────────────────────┘
```

### 7.2 名义状态更新（IMU积分）

```
输入：IMU测量 a_m, ω_m，当前名义状态 x̂(k)

更新步骤：
    1. 计算名义加速度（去偏置）：
        a_nom = a_m - b̂_a(k)
    
    2. 计算名义角速度（去偏置）：
        ω_nom = ω_m - b̂_g(k)
    
    3. 位置积分（二阶）：
        p̂(k+1) = p̂(k) + v̂(k)·Δt + ½·R(q̂(k))·a_nom·Δt²
    
    4. 速度积分：
        v̂(k+1) = v̂(k) + R(q̂(k))·a_nom·Δt - g·Δt
    
    5. 姿态积分（四元数乘法）：
        θ = ||ω_nom||·Δt
        if θ > 1e-10:
            δq = [cos(θ/2), sin(θ/2)·ω_nom/||ω_nom||]
        else:
            δq = [1, ω_nom·Δt/2]
        q̂(k+1) = q̂(k) ⊗ δq
    
    6. 偏置不变（假设常值）：
        b̂_a(k+1) = b̂_a(k)
        b̂_g(k+1) = b̂_g(k)
```

### 7.3 误差状态预测（卡尔曼传播）

```
输入：误差状态 δx(k) = 0（因为上次注入后已重置），协方差 P(k)

步骤：
    1. 计算F矩阵（用当前名义状态）：
        a_nom = a_m - b̂_a
        ω_nom = ω_m - b̂_g
        F = f(a_nom, ω_nom, R(q̂))    见第5.6节
    
    2. 离散化：
        Fd = I + F·Δt
        Gd = G·Δt
    
    3. 误差状态预测：
        δx⁻(k+1) = Fd·δx(k) = 0    （因为δx(k)=0）
    
    4. 协方差预测：
        P⁻(k+1) = Fd·P(k)·Fdᵀ + Qd
    
    其中 Qd = Gd·Q·Gdᵀ 是离散过程噪声协方差
```

### 7.4 IMU预积分的工程意义

```
预积分的工程价值：

传统方法：
    每收到一个IMU数据，立即更新名义状态
    需要高频率运行（200-1000Hz）
    对处理器要求高

预积分方法：
    在两次外部观测之间，累积IMU预积分量
    只在外部观测到来时，才执行完整的ESKF更新
    可以降低滤波器运行频率（如50Hz）
    
    预积分量：
        Δp = Σ v(k)·Δt + ½·R(k)·a(k)·Δt²
        Δv = Σ R(k)·a(k)·Δt
        Δq = Π δq(k)
    
    优点：
    1. 降低计算量
    2. 允许批量处理IMU数据
    3. 便于与视觉/LiDAR融合
```

---

## 八、更新步骤（Correction）

### 8.1 观测模型设计

```
GPS观测模型：
    z_gps = [p_x, p_y, p_z]ᵀ
    
    观测方程（在误差状态空间中）：
    h_gps(δx) = p̂ + δp = p_true
    
    线性化：
    H_gps = [I₃  0₃  0₃  0₃  0₃]    3×15矩阵

气压计观测模型：
    z_baro = h_baro = p̂_z + δp_z
    
    H_baro = [0  0  1  0  0  ... 0]    1×15矩阵

视觉观测模型（特征点观测）：
    z_vis = [u, v]ᵀ（像素坐标）
    
    非线性观测方程：
    z_vis = π(R(q_true)·(p_true - p_cam) + t_cam)
    
    线性化（需要雅可比）：
    H_vis = ∂h/∂δx | δx=0
```

### 8.2 ESKF更新方程

```
标准卡尔曼更新（在误差状态空间中）：

1. 新息：
    ỹ = z - h(x̂)    （注意：用名义状态计算预测观测）

2. 新息协方差：
    S = H·P⁻·Hᵀ + R

3. 卡尔曼增益：
    K = P⁻·Hᵀ·S⁻¹

4. 误差状态更新：
    δx⁺ = δx⁻ + K·ỹ = 0 + K·ỹ = K·ỹ

5. 协方差更新（Joseph形式，数值更稳定）：
    P⁺ = (I - K·H)·P⁻·(I - K·H)ᵀ + K·R·Kᵀ

关键点：
    1. δx⁻ = 0（因为上次注入后已重置）
    2. 更新后 δx⁺ ≠ 0（这就是我们需要注入的修正量）
    3. 协方差P只反映误差状态的不确定性
```

### 8.3 多传感器融合

```
当有多个传感器观测时，逐个执行更新：

GPS更新：
    用 H_gps, R_gps 执行一次标准更新
    更新 δx 和 P

气压计更新：
    用 H_baro, R_baro 执行一次标准更新
    更新 δx 和 P

视觉更新：
    用 H_vis, R_vis 执行一次标准更新
    更新 δx 和 P

顺序不影响最终结果（在高斯假设下）
但会影响数值精度（建议先更新约束更强的传感器）
```

---

## 九、状态注入（Injection）

### 9.1 注入操作

```
当误差状态 δx⁺ 被计算出来后，需要将其"注入"到名义状态：

x̂_new = x̂ ⊕ δx⁺

具体操作：

1. 位置注入（加法）：
    p̂_new = p̂ + δp⁺

2. 速度注入（加法）：
    v̂_new = v̂ + δv⁺

3. 姿态注入（四元数乘法）：
    δq = [1, δθ⁺_x/2, δθ⁺_y/2, δθ⁺_z/2]    一阶近似
    q̂_new = q̂ ⊗ δq
    
    精确形式：
    θ = ||δθ⁺||
    δq = [cos(θ/2), sin(θ/2)·δθ⁺/θ]
    q̂_new = q̂ ⊗ δq

4. 偏置注入（加法）：
    b̂_a_new = b̂_a + δb_a⁺
    b̂_g_new = b̂_g + δb_g⁺
```

### 9.2 误差状态重置

```
注入后，误差状态必须重置为零：

δx ← 0

原因：
    1. δx⁺ 已经被注入到名义状态中
    2. 如果不重置，下次更新会重复应用相同的修正
    3. 重置后，P矩阵重新从零开始累积不确定性

重置操作：
    δx = [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]ᵀ
    
注意：P矩阵不重置！
    P 反映的是误差状态的不确定性
    重置 δx 不影响 P 的含义
```

### 9.3 注入后的协方差修正

```
注入后，由于δx被重置，协方差矩阵需要修正：

原始P⁺：反映的是注入前的误差状态不确定性
重置后：误差状态变为0，但不确定性应该保持不变

实际上：不需要修改P
    因为P反映的是"误差状态的协方差"
    重置δx = 0只是将误差状态归零
    不改变我们对误差的不确定性

但有一个微妙之处：
    注入操作改变了名义状态
    而F矩阵依赖于名义状态
    下一次预测步会用新的F矩阵
    
    这已经通过F矩阵的更新自然处理了
```

---

## 十、与EKF的本质区别

### 10.1 全面对比

| 对比维度 | EKF（直接状态估计） | ESKF（误差状态估计） |
|---------|-------------------|---------------------|
| **估计目标** | 真实状态 x | 误差状态 δx |
| **状态维度** | 16维（含四元数4维） | 15维（姿态用3维小角度） |
| **状态空间** | 欧几里得空间 Rn | 切空间（始终是Rn） |
| **线性化位置** | 在当前估计点展开 | 在名义状态展开（误差=0处） |
| **四元数处理** | 直接加法（破坏约束） | 乘法注入（保持约束） |
| **协方差含义** | 真实状态的不确定性 | 误差状态的不确定性 |
| **数值稳定性** | 差（四元数约束问题） | 好（误差始终是向量） |
| **实现复杂度** | 中等 | 较高（需要注入步骤） |
| **计算量** | 较低 | 中等（双轨更新） |
| **适用场景** | 线性/弱非线性系统 | 强非线性+流形约束系统 |

### 10.2 线性化位置对比

```
EKF线性化：
    在当前估计 x̂ 处展开
    x̂ 可能远离真实值
    高阶项不可忽略
    线性化误差大

ESKF线性化：
    在名义状态 x̂ 处展开
    名义状态由IMU积分驱动，通常接近真实值
    误差 δx 很小（接近0）
    在 δx=0 处展开，高阶项可忽略
    线性化误差小
```

### 10.3 四元数处理对比

```
EKF：
    q̂_new = q̂ + K·(z - h(q̂))    加法操作
    ||q̂_new|| ≠ 1                  破坏单位约束
    需要归一化                      引入额外误差
    协方差矩阵含义改变              P不再准确

ESKF：
    δq = exp(δθ⁺/2)               指数映射
    q̂_new = q̂ ⊗ δq                乘法操作
    ||q̂_new|| = 1                  自动保持单位约束
    不需要归一化                    无额外误差
    协方差矩阵含义保持              P始终准确
```

---

## 十一、工程实现（嵌入式重点）

### 11.1 C语言数据结构

```c
#include <math.h>
#include <string.h>

#define ESKF_DIM 15        // 误差状态维度
#define QUAT_DIM 4         // 四元数维度
#define IMU_BUF_SIZE 100   // IMU缓冲区大小

// 四元数结构
typedef struct {
    float w, x, y, z;
} quat_t;

// IMU测量
typedef struct {
    float accel[3];   // 加速度计 [m/s²]
    float gyro[3];    // 陀螺仪 [rad/s]
    float timestamp;  // 时间戳 [s]
} imu_data_t;

// 名义状态
typedef struct {
    float pos[3];     // 位置 [m]
    float vel[3];     // 速度 [m/s]
    quat_t quat;      // 姿态四元数
    float bias_a[3];  // 加速度计偏置 [m/s²]
    float bias_g[3];  // 陀螺仪偏置 [rad/s]
} nominal_state_t;

// ESKF核心结构
typedef struct {
    // 名义状态
    nominal_state_t nominal;
    
    // 误差状态协方差矩阵 P (15×15)
    float P[ESKF_DIM][ESKF_DIM];
    
    // 过程噪声协方差 Q (9×9)
    float Q[9][9];
    
    // 时间步长
    float dt;
    
    // IMU数据缓存
    imu_data_t imu_buf[IMU_BUF_SIZE];
    int imu_count;
    
    // 初始化标志
    int initialized;
} eskf_t;
```

### 11.2 四元数运算函数

```c
// 四元数乘法
quat_t quat_mul(quat_t a, quat_t b) {
    quat_t c;
    c.w = a.w*b.w - a.x*b.x - a.y*b.y - a.z*b.z;
    c.x = a.w*b.x + a.x*b.w + a.y*b.z - a.z*b.y;
    c.y = a.w*b.y - a.x*b.z + a.y*b.w + a.z*b.x;
    c.z = a.w*b.z + a.x*b.y - a.y*b.x + a.z*b.w;
    return c;
}

// 四元数归一化
void quat_normalize(quat_t *q) {
    float n = sqrtf(q->w*q->w + q->x*q->x + q->y*q->y + q->z*q->z);
    if (n > 1e-10f) {
        q->w /= n; q->x /= n; q->y /= n; q->z /= n;
    }
}

// 轴角转四元数（小角度近似）
quat_t axis_angle_to_quat(float ax, float ay, float az) {
    float angle = sqrtf(ax*ax + ay*ay + az*az);
    quat_t q;
    if (angle > 1e-10f) {
        float half = angle * 0.5f;
        float s = sinf(half) / angle;
        q.w = cosf(half);
        q.x = ax * s;
        q.y = ay * s;
        q.z = az * s;
    } else {
        q.w = 1.0f;
        q.x = ax * 0.5f;
        q.y = ay * 0.5f;
        q.z = az * 0.5f;
    }
    return q;
}

// 四元数转旋转矩阵
void quat_to_R(quat_t q, float R[3][3]) {
    float w=q.w, x=q.x, y=q.y, z=q.z;
    R[0][0] = 1-2*(y*y+z*z);  R[0][1] = 2*(x*y-w*z);    R[0][2] = 2*(x*z+w*y);
    R[1][0] = 2*(x*y+w*z);    R[1][1] = 1-2*(x*x+z*z);  R[1][2] = 2*(y*z-w*x);
    R[2][0] = 2*(x*z-w*y);    R[2][1] = 2*(y*z+w*x);    R[2][2] = 1-2*(x*x+y*y);
}

// 四元数转欧拉角（Roll, Pitch, Yaw）
void quat_to_euler(quat_t q, float *roll, float *pitch, float *yaw) {
    *roll  = atan2f(2*(q.w*q.x + q.y*q.z), 1-2*(q.x*q.x+q.y*q.y));
    *pitch = asinf(2*(q.w*q.y - q.z*q.x));
    *yaw   = atan2f(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y+q.z*q.z));
}
```

### 11.3 ESKF初始化

```c
void eskf_init(eskf_t *eskf) {
    // 初始化名义状态
    eskf->nominal.pos[0] = 0; eskf->nominal.pos[1] = 0; eskf->nominal.pos[2] = 0;
    eskf->nominal.vel[0] = 0; eskf->nominal.vel[1] = 0; eskf->nominal.vel[2] = 0;
    eskf->nominal.quat.w = 1; eskf->nominal.quat.x = 0;
    eskf->nominal.quat.y = 0; eskf->nominal.quat.z = 0;
    memset(eskf->nominal.bias_a, 0, sizeof(eskf->nominal.bias_a));
    memset(eskf->nominal.bias_g, 0, sizeof(eskf->nominal.bias_g));
    
    // 初始化协方差矩阵
    memset(eskf->P, 0, sizeof(eskf->P));
    // 位置初始不确定性
    eskf->P[0][0] = 1.0f; eskf->P[1][1] = 1.0f; eskf->P[2][2] = 1.0f;
    // 速度初始不确定性
    eskf->P[3][3] = 0.1f; eskf->P[4][4] = 0.1f; eskf->P[5][5] = 0.1f;
    // 姿态初始不确定性
    eskf->P[6][6] = 0.01f; eskf->P[7][7] = 0.01f; eskf->P[8][8] = 0.01f;
    // 偏置初始不确定性
    eskf->P[9][9]  = 0.001f; eskf->P[10][10] = 0.001f; eskf->P[11][11] = 0.001f;
    eskf->P[12][12] = 0.0001f; eskf->P[13][13] = 0.0001f; eskf->P[14][14] = 0.0001f;
    
    // 初始化过程噪声
    memset(eskf->Q, 0, sizeof(eskf->Q));
    eskf->Q[0][0] = eskf->Q[1][1] = eskf->Q[2][2] = 0.01f;    // 加速度噪声
    eskf->Q[3][3] = eskf->Q[4][4] = eskf->Q[5][5] = 0.001f;   // 角速度噪声
    eskf->Q[6][6] = eskf->Q[7][7] = eskf->Q[8][8] = 1e-6f;    // 偏置驱动噪声
    
    eskf->dt = 0.005f;  // 5ms = 200Hz
    eskf->initialized = 0;
    eskf->imu_count = 0;
}
```

### 11.4 名义状态更新（IMU积分）

```c
void eskf_nominal_predict(eskf_t *eskf, float accel[3], float gyro[3]) {
    float dt = eskf->dt;
    nominal_state_t *nom = &eskf->nominal;
    
    // 去偏置
    float a_nom[3] = {
        accel[0] - nom->bias_a[0],
        accel[1] - nom->bias_a[1],
        accel[2] - nom->bias_a[2]
    };
    float w_nom[3] = {
        gyro[0] - nom->bias_g[0],
        gyro[1] - nom->bias_g[1],
        gyro[2] - nom->bias_g[2]
    };
    
    // 旋转矩阵
    float R[3][3];
    quat_to_R(nom->quat, R);
    
    // 世界坐标系加速度
    float a_world[3];
    for (int i = 0; i < 3; i++) {
        a_world[i] = 0;
        for (int j = 0; j < 3; j++)
            a_world[i] += R[i][j] * a_nom[j];
    }
    a_world[2] -= 9.81f;  // 减去重力
    
    // 位置积分（二阶）
    for (int i = 0; i < 3; i++)
        nom->pos[i] += nom->vel[i]*dt + 0.5f*a_world[i]*dt*dt;
    
    // 速度积分
    for (int i = 0; i < 3; i++)
        nom->vel[i] += a_world[i] * dt;
    
    // 姿态积分（四元数乘法）
    float theta = sqrtf(w_nom[0]*w_nom[0] + w_nom[1]*w_nom[1] + w_nom[2]*w_nom[2]) * dt;
    quat_t dq;
    if (theta > 1e-10f) {
        float half = theta * 0.5f;
        float s = sinf(half) / theta;
        dq.w = cosf(half);
        dq.x = w_nom[0] * dt * s;
        dq.y = w_nom[1] * dt * s;
        dq.z = w_nom[2] * dt * s;
    } else {
        dq.w = 1.0f;
        dq.x = w_nom[0] * dt * 0.5f;
        dq.y = w_nom[1] * dt * 0.5f;
        dq.z = w_nom[2] * dt * 0.5f;
    }
    nom->quat = quat_mul(nom->quat, dq);
    quat_normalize(&nom->quat);
    
    // 偏置不变（随机游走）
    // nom->bias_a, nom->bias_g 保持不变
}
```

### 11.5 误差状态预测（协方差传播）

```c
void eskf_error_predict(eskf_t *eskf, float accel[3], float gyro[3]) {
    float dt = eskf->dt;
    nominal_state_t *nom = &eskf->nominal;
    
    // 去偏置后的名义值
    float a_nom[3] = {
        accel[0] - nom->bias_a[0],
        accel[1] - nom->bias_a[1],
        accel[2] - nom->bias_a[2]
    };
    float w_nom[3] = {
        gyro[0] - nom->bias_g[0],
        gyro[1] - nom->bias_g[1],
        gyro[2] - nom->bias_g[2]
    };
    
    // 旋转矩阵
    float R[3][3];
    quat_to_R(nom->quat, R);
    
    // 构建F矩阵（15×15）
    float F[ESKF_DIM][ESKF_DIM] = {0};
    
    // F[0:3, 3:6] = I（位置误差受速度误差影响）
    F[0][3] = F[1][4] = F[2][5] = 1.0f;
    
    // F[3:6, 6:9] = -R·[a_nom]×（速度误差受姿态误差影响）
    float a_cross[3][3] = {0};
    a_cross[0][1] = -a_nom[2]; a_cross[0][2] =  a_nom[1];
    a_cross[1][0] =  a_nom[2]; a_cross[1][2] = -a_nom[0];
    a_cross[2][0] = -a_nom[1]; a_cross[2][1] =  a_nom[0];
    
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) {
            F[3+i][6+j] = 0;
            for (int k = 0; k < 3; k++)
                F[3+i][6+j] -= R[i][k] * a_cross[k][j];
        }
    
    // F[3:6, 9:12] = -R（速度误差受加速度偏置误差影响）
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            F[3+i][9+j] = -R[i][j];
    
    // F[6:9, 6:9] = -[w_nom]×（姿态误差受自身影响）
    float w_cross[3][3] = {0};
    w_cross[0][1] = -w_nom[2]; w_cross[0][2] =  w_nom[1];
    w_cross[1][0] =  w_nom[2]; w_cross[1][2] = -w_nom[0];
    w_cross[2][0] = -w_nom[1]; w_cross[2][1] =  w_nom[0];
    
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            F[6+i][6+j] = -w_cross[i][j];
    
    // F[6:9, 12:15] = -I（姿态误差受陀螺偏置误差影响）
    F[6][12] = F[7][13] = F[8][14] = -1.0f;
    
    // 离散化：Fd = I + F·dt
    float Fd[ESKF_DIM][ESKF_DIM];
    for (int i = 0; i < ESKF_DIM; i++)
        for (int j = 0; j < ESKF_DIM; j++)
            Fd[i][j] = (i == j ? 1.0f : 0.0f) + F[i][j] * dt;
    
    // 协方差传播：P = Fd·P·Fdᵀ + Qd
    float P_new[ESKF_DIM][ESKF_DIM] = {0};
    for (int i = 0; i < ESKF_DIM; i++)
        for (int j = 0; j < ESKF_DIM; j++)
            for (int k = 0; k < ESKF_DIM; k++)
                for (int l = 0; l < ESKF_DIM; l++)
                    P_new[i][j] += Fd[i][k] * eskf->P[k][l] * Fd[j][l];
    
    // 加上过程噪声
    for (int i = 0; i < ESKF_DIM; i++)
        for (int j = 0; j < ESKF_DIM; j++)
            eskf->P[i][j] = P_new[i][j];
    
    // 加上离散过程噪声 Qd = G·Q·Gᵀ·dt
    // 简化：直接加对角项
    eskf->P[0][0] += eskf->Q[0][0]*dt*dt;
    eskf->P[1][1] += eskf->Q[1][1]*dt*dt;
    eskf->P[2][2] += eskf->Q[2][2]*dt*dt;
    eskf->P[3][3] += eskf->Q[3][3]*dt*dt;
    eskf->P[4][4] += eskf->Q[4][4]*dt*dt;
    eskf->P[5][5] += eskf->Q[5][5]*dt*dt;
    eskf->P[6][6] += eskf->Q[6][6]*dt*dt;
    eskf->P[7][7] += eskf->Q[7][7]*dt*dt;
    eskf->P[8][8] += eskf->Q[8][8]*dt*dt;
    eskf->P[9][9]   += eskf->Q[0][0]*dt;
    eskf->P[10][10] += eskf->Q[1][1]*dt;
    eskf->P[11][11] += eskf->Q[2][2]*dt;
    eskf->P[12][12] += eskf->Q[6][6]*dt;
    eskf->P[13][13] += eskf->Q[7][7]*dt;
    eskf->P[14][14] += eskf->Q[8][8]*dt;
}
```

### 11.6 GPS观测更新

```c
void eskf_update_gps(eskf_t *eskf, float gps_pos[3]) {
    // 观测矩阵 H (3×15)
    float H[3][ESKF_DIM] = {0};
    H[0][0] = 1.0f;  // 观测px
    H[1][1] = 1.0f;  // 观测py
    H[2][2] = 1.0f;  // 观测pz
    
    // 观测噪声 R (3×3)
    float R_gps[3][3] = {0};
    R_gps[0][0] = 2.5f;  // GPS x噪声 [m]
    R_gps[1][1] = 2.5f;  // GPS y噪声 [m]
    R_gps[2][2] = 5.0f;  // GPS z噪声 [m]（高度精度较差）
    
    // 新息 y = z - h(x̂)
    float y[3];
    for (int i = 0; i < 3; i++)
        y[i] = gps_pos[i] - eskf->nominal.pos[i];
    
    // S = H·P·Hᵀ + R
    float S[3][3] = {0};
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) {
            S[i][j] = R_gps[i][j];
            for (int k = 0; k < ESKF_DIM; k++)
                for (int l = 0; l < ESKF_DIM; l++)
                    S[i][j] += H[i][k] * eskf->P[k][l] * H[j][l];
        }
    
    // S⁻¹ (3×3矩阵求逆)
    float det = S[0][0]*(S[1][1]*S[2][2]-S[1][2]*S[2][1])
              - S[0][1]*(S[1][0]*S[2][2]-S[1][2]*S[2][0])
              + S[0][2]*(S[1][0]*S[2][1]-S[1][1]*S[2][0]);
    if (fabsf(det) < 1e-10f) return;
    
    float S_inv[3][3];
    S_inv[0][0] = (S[1][1]*S[2][2]-S[1][2]*S[2][1]) / det;
    S_inv[0][1] = (S[0][2]*S[2][1]-S[0][1]*S[2][2]) / det;
    S_inv[0][2] = (S[0][1]*S[1][2]-S[0][2]*S[1][1]) / det;
    S_inv[1][0] = (S[1][2]*S[2][0]-S[1][0]*S[2][2]) / det;
    S_inv[1][1] = (S[0][0]*S[2][2]-S[0][2]*S[2][0]) / det;
    S_inv[1][2] = (S[0][2]*S[1][0]-S[0][0]*S[1][2]) / det;
    S_inv[2][0] = (S[1][0]*S[2][1]-S[1][1]*S[2][0]) / det;
    S_inv[2][1] = (S[0][1]*S[2][0]-S[0][0]*S[2][1]) / det;
    S_inv[2][2] = (S[0][0]*S[1][1]-S[0][1]*S[1][0]) / det;
    
    // K = P·Hᵀ·S⁻¹
    float K[ESKF_DIM][3] = {0};
    for (int i = 0; i < ESKF_DIM; i++)
        for (int j = 0; j < 3; j++)
            for (int k = 0; k < ESKF_DIM; k++)
                for (int l = 0; l < 3; l++)
                    K[i][j] += eskf->P[i][k] * H[l][k] * S_inv[l][j];
    
    // 误差状态更新 δx = K·y
    float dx[ESKF_DIM] = {0};
    for (int i = 0; i < ESKF_DIM; i++)
        for (int j = 0; j < 3; j++)
            dx[i] += K[i][j] * y[j];
    
    // 状态注入
    eskf_inject(eskf, dx);
    
    // 协方差更新（Joseph形式）
    float P_new[ESKF_DIM][ESKF_DIM];
    float I_KH[ESKF_DIM][ESKF_DIM];
    for (int i = 0; i < ESKF_DIM; i++)
        for (int j = 0; j < ESKF_DIM; j++) {
            I_KH[i][j] = (i == j ? 1.0f : 0.0f);
            for (int k = 0; k < 3; k++)
                I_KH[i][j] -= K[i][k] * H[k][j];
        }
    
    for (int i = 0; i < ESKF_DIM; i++)
        for (int j = 0; j < ESKF_DIM; j++) {
            P_new[i][j] = 0;
            for (int k = 0; k < ESKF_DIM; k++)
                for (int l = 0; l < ESKF_DIM; l++)
                    P_new[i][j] += I_KH[i][k] * eskf->P[k][l] * I_KH[j][l];
            for (int k = 0; k < 3; k++)
                P_new[i][j] += K[i][k] * R_gps[k][k] * K[j][k];
        }
    
    memcpy(eskf->P, P_new, sizeof(eskf->P));
}
```

### 11.7 状态注入与重置

```c
void eskf_inject(eskf_t *eskf, float dx[ESKF_DIM]) {
    nominal_state_t *nom = &eskf->nominal;
    
    // 位置注入（加法）
    nom->pos[0] += dx[0];
    nom->pos[1] += dx[1];
    nom->pos[2] += dx[2];
    
    // 速度注入（加法）
    nom->vel[0] += dx[3];
    nom->vel[1] += dx[4];
    nom->vel[2] += dx[5];
    
    // 姿态注入（四元数乘法）
    quat_t dq = axis_angle_to_quat(dx[6], dx[7], dx[8]);
    nom->quat = quat_mul(nom->quat, dq);
    quat_normalize(&nom->quat);
    
    // 偏置注入（加法）
    nom->bias_a[0] += dx[9];
    nom->bias_a[1] += dx[10];
    nom->bias_a[2] += dx[11];
    nom->bias_g[0] += dx[12];
    nom->bias_g[1] += dx[13];
    nom->bias_g[2] += dx[14];
    
    // 误差状态重置为零（在调用者中完成）
}
```

### 11.8 主循环

```c
// IMU中断服务程序（200Hz）
void EXTI_IMU_IRQHandler(void) {
    imu_data_t imu;
    bmi323_read_accel_gyro(&imu.accel[0], &imu.gyro[0]);
    imu.timestamp = get_timestamp_ms() / 1000.0f;
    
    // 名义状态更新
    eskf_nominal_predict(&eskf, imu.accel, imu.gyro);
    
    // 误差状态协方差预测
    eskf_error_predict(&eskf, imu.accel, imu.gyro);
    
    // 存储IMU数据
    eskf.imu_buf[eskf.imu_count % IMU_BUF_SIZE] = imu;
    eskf.imu_count++;
}

// 固定周期滤波器更新（50Hz）
void eskf_update_loop(void) {
    static uint32_t last_update = 0;
    uint32_t now = get_timestamp_ms();
    
    if (now - last_update < 20) return;  // 50Hz
    last_update = now;
    
    // GPS更新（如果有新数据）
    if (gps_has_new_data()) {
        float gps_pos[3];
        gps_get_position(&gps_pos[0], &gps_pos[1], &gps_pos[2]);
        eskf_update_gps(&eskf, gps_pos);
    }
    
    // 气压计更新
    if (bmp280_has_new_data()) {
        float alt = bmp280_read_altitude();
        eskf_update_baro(&eskf, alt);
    }
    
    // 输出当前状态
    float roll, pitch, yaw;
    quat_to_euler(eskf.nominal.quat, &roll, &pitch, &yaw);
    printf("Pos: %.2f, %.2f, %.2f | Att: %.1f, %.1f, %.1f\n",
           eskf.nominal.pos[0], eskf.nominal.pos[1], eskf.nominal.pos[2],
           roll*57.3f, pitch*57.3f, yaw*57.3f);
}
```

---

## 十二、应用案例：无人机IMU+GPS融合

### 12.1 系统配置

```
硬件：
    MCU：GD32F303CBT6（120MHz Cortex-M4F）
    IMU：BMI323（200Hz，加速度计+陀螺仪）
    GPS：NEO-M8N（5Hz，NMEA协议）
    气压计：BMP280（50Hz）

传感器参数：
    加速度计噪声：σ_a = 0.03 m/s²
    陀螺仪噪声：σ_g = 0.01 rad/s
    加速度偏置稳定性：σ_ba = 0.001 m/s²
    陀螺偏置稳定性：σ_bg = 0.0001 rad/s
    GPS噪声：σ_gps = 2.5 m
    气压计噪声：σ_baro = 1.0 m
```

### 12.2 初始化流程

```
1. 上电后静止检测（5秒）
    采集1000个IMU样本
    计算平均加速度 → 估计初始姿态
    计算平均角速度 → 估计初始偏置
    设定初始协方差

2. 姿态初始化
    加速度计测量重力方向 → 初始Roll/Pitch
    磁力计（如果有）→ 初始Yaw
    无磁力计时：Yaw = 0，等待GPS航向收敛

3. 偏置初始化
    b̂_a = -mean(a_meas) + [0,0,g]ᵀ  （静止时加速度=-重力）
    b̂_g = -mean(ω_meas)              （静止时角速度=0）

4. 协方差初始化
    P = diag(1, 1, 5, 0.1, 0.1, 0.1, 0.01, 0.01, 0.1, 0.001, 0.001, 0.001, 1e-4, 1e-4, 1e-4)
    
    位置不确定性较大（GPS未锁定时）
    姿态不确定性适中
    偏置不确定性较小（从静止估计）
```

### 12.3 运行流程

```
┌─────────────────────────────────────────────────────────────┐
│                    ESKF无人机融合流程                        │
│                                                             │
│  IMU 200Hz                                                  │
│     │                                                       │
│     ▼                                                       │
│  ┌──────────────┐                                          │
│  │ 名义状态更新  │ ← 非线性IMU积分                          │
│  │ p, v, q 更新  │                                          │
│  └──────────────┘                                          │
│     │                                                       │
│     ▼                                                       │
│  ┌──────────────┐                                          │
│  │ 误差状态预测  │ ← F矩阵 + 协方差传播                     │
│  │ P 更新       │                                          │
│  └──────────────┘                                          │
│     │                                                       │
│     ├─────────────────────────────────────────────┐        │
│     │                                             │        │
│     ▼                                             ▼        │
│  GPS 5Hz                                     气压计 50Hz   │
│  ┌──────────────┐                           ┌──────────┐   │
│  │ GPS更新      │                           │气压计更新│   │
│  │ δx += K·y    │                           │δx += K·y │   │
│  │ P 更新       │                           │P 更新    │   │
│  └──────────────┘                           └──────────┘   │
│     │                                                       │
│     ▼                                                       │
│  ┌──────────────┐                                          │
│  │ 状态注入      │ ← x̂ ⊕ δx                               │
│  │ δx ← 0       │                                          │
│  └──────────────┘                                          │
│     │                                                       │
│     ▼                                                       │
│  输出：位置、速度、姿态 → 飞控系统                          │
└─────────────────────────────────────────────────────────────┘
```

### 12.4 收敛过程

```
阶段1：初始化（0-5秒）
    静止检测，偏置估计
    协方差P较大，卡尔曼增益K较大
    主要依赖IMU积分

阶段2：GPS锁定（5-30秒）
    GPS首次定位，位置修正
    P快速减小，K快速调整
    位置从初始值跳变到GPS位置

阶段3：稳态运行（30秒后）
    GPS持续更新，IMU提供高频修正
    位置误差 < 2.5m（GPS精度限制）
    速度误差 < 0.5m/s
    姿态误差 < 2°

收敛判据：
    trace(P) < 阈值
    位置新息 |ỹ| < 3σ（连续N次）
    速度新息稳定
```

---

## 十三、ESKF调参指南

### 13.1 过程噪声Q调参

```
Q矩阵影响预测步的权重：

Q 增大：
    卡尔曼增益K增大
    滤波器更信任观测
    跟踪快，但噪声大

Q 减小：
    卡尔曼增益K减小
    滤波器更信任模型
    平滑好，但跟踪慢

调参建议：
    加速度噪声：σ_a = 0.01 ~ 0.1 m/s²
    角速度噪声：σ_g = 0.001 ~ 0.01 rad/s
    偏置驱动噪声：σ_b = 1e-6 ~ 1e-4

    从大值开始，逐渐减小直到收敛
```

### 13.2 观测噪声R调参

```
R矩阵影响观测步的权重：

R 增大：
    卡尔曼增益K减小
    滤波器更信任模型
    对观测噪声鲁棒

R 减小：
    卡尔曼增益K增大
    滤波器更信任观测
    跟踪快，但噪声敏感

GPS R典型值：
    σ_gps = 2.5 ~ 10 m（取决于GPS质量）

气压计 R典型值：
    σ_baro = 0.5 ~ 5 m
```

---

## 十四、总结与学习路线

### 14.1 核心要点

| 概念 | 内容 |
|------|------|
| 状态拆分 | 名义状态（IMU积分）+ 误差状态（滤波估计） |
| 线性化优势 | 误差状态在零点展开，高阶项可忽略 |
| 四元数处理 | 乘法注入（指数映射），保持单位约束 |
| 双轨更新 | 名义状态非线性积分，误差状态线性传播 |
| 注入重置 | 估计的误差注入名义状态，δx重置为零 |

### 14.2 ESKF vs ESKF选择指南

```
选择ESKF的条件：
    1. 使用IMU（四元数姿态估计）
    2. 需要长时间运行（偏置估计）
    3. 多传感器融合（GPS/视觉/气压计）
    4. 对数值稳定性有要求

选择EKF的条件：
    1. 线性或弱非线性系统
    2. 状态变量是欧几里得空间的向量
    3. 不涉及四元数/旋转矩阵
    4. 实现简单性优先
```

### 14.3 完整学习路线

```
线性代数基础
    ↓
状态空间建模
    ↓
标准卡尔曼滤波
    ↓
EKF推导
    ↓
IMU姿态解算
    ↓
ESKF推导与实现 ← 您在这里
    ↓
GPS/IMU融合
    ↓
SLAM中的EKF
    ↓
VIO（视觉惯性里程计）

→ 您已经掌握了惯性导航的核心算法！
```

---

**上一章：** [SLAM中的EKF →](15-ekf-slam.md)

**上一篇：** [GPS+IMU扩展卡尔曼滤波融合 →](14-gps-imu-fusion.md)
