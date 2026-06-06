# 扩展卡尔曼滤波(EKF)完整推导

> **适用人群：** 嵌入式工程师、传感器融合开发者
>
> **前置要求：** 标准卡尔曼滤波、雅可比矩阵、泰勒展开
>
> **学习目标：** 从标准KF出发，逐步推导EKF的完整预测和更新步骤，理解F和H矩阵的来源

---

## 一、从标准KF到EKF：为什么需要扩展

### 1.1 标准KF的局限

```
标准KF假设线性系统：
    x(k+1) = A·x(k) + B·u(k)     线性
    z(k) = H·x(k) + v(k)         线性

但实际系统往往是非线性的：
    姿态估计：ω × q（四元数乘法）
    GPS定位：√((x-xₛ)²+(y-yₛ)²+(z-zₛ)²)
    机器人运动：v·cos(θ), v·sin(θ)
```

### 1.2 EKF的核心思想

```
在当前估计值处，将非线性函数做一阶泰勒展开：
    f(x) ≈ f(x̂) + F·(x - x̂)    F = ∂f/∂x（雅可比）
    h(x) ≈ h(x̂) + H·(x - x̂)    H = ∂h/∂x（雅可比）

然后用标准KF的框架，但：
    用 f(x̂) 代替 A·x̂（直接用非线性函数预测）
    用 F 代替 A（雅可比矩阵用于协方差传播）
    用 h(x̂) 代替 H·x̂（直接用非线性函数计算期望观测）
    用 H 代替 H（雅可比矩阵用于增益计算）
```

---

## 二、EKF预测步完整推导

### 2.1 非线性系统模型

```
状态方程：x(k+1) = f(x(k), u(k)) + w(k)
观测方程：z(k) = h(x(k)) + v(k)

其中 f 和 h 是非线性函数，w 和 v 是高斯噪声
```

### 2.2 状态预测

```
标准KF：x̂⁻ = A·x̂ + B·u（线性预测）

EKF：x̂⁻ = f(x̂, u)（直接用非线性函数）

为什么可以这样做？
因为 f(x̂) 就是"在当前估计值处，函数的值"
这是对"下一时刻状态"的最佳猜测
```

### 2.3 协方差预测（关键推导）

```
协方差的定义：P = E[(x - x̂)(x - x̂)ᵀ]

预测误差：e⁻ = x - x̂⁻
        = f(x, u) + w - f(x̂, u)
        ≈ f(x̂, u) + F·(x - x̂) + w - f(x̂, u)    （泰勒展开）
        = F·e + w

其中 e = x - x̂ 是上一步的估计误差

预测协方差：
P⁻ = E[e⁻·e⁻ᵀ]
   = E[(F·e + w)(F·e + w)ᵀ]
   = E[F·e·eᵀ·Fᵀ] + E[w·wᵀ]    （交叉项期望为零）
   = F·E[e·eᵀ]·Fᵀ + E[w·wᵀ]
   = F·P·Fᵀ + Q

→ 协方差预测公式：P⁻ = F·P·Fᵀ + Q
→ 这里 F 是雅可比矩阵，不是常数矩阵A
```

### 2.4 F矩阵（状态转移雅可比）的来源

```
F = ∂f/∂x |_{x̂}

即：非线性状态转移函数 f 对状态 x 的偏导数矩阵

对于状态 x = [x₁, x₂, ..., xₙ]ᵀ：

F[i][j] = ∂fᵢ/∂xⱼ |_{x̂}

在每个时间步，F 都在当前估计值 x̂ 处重新计算
```

---

## 三、EKF更新步完整推导

### 3.1 观测的线性化

```
非线性观测：z = h(x) + v

在 x̂⁻ 处线性化：
h(x) ≈ h(x̂⁻) + H·(x - x̂⁻)

其中 H = ∂h/∂x |_{x̂⁻}
```

### 3.2 新息（Innovation）

```
新息：ỹ = z - h(x̂⁻)

注意：这里用 h(x̂⁻) 而不是 H·x̂⁻
因为 h 是非线性的，我们需要先计算函数值

ỹ 的含义：实际观测与"如果状态是x̂⁻时的期望观测"之间的差异
```

### 3.3 卡尔曼增益

```
K = P⁻·Hᵀ·(H·P⁻·Hᵀ + R)⁻¹

推导过程（与标准KF相同）：
1. 估计误差：e = x - x̂
2. 新息：ỹ = h(x) + v - h(x̂⁻) ≈ H·e + v
3. 新息协方差：S = E[ỹ·ỹᵀ] = H·P⁻·Hᵀ + R
4. 互协方差：E[e·ỹᵀ] = P⁻·Hᵀ
5. 最优增益：K = P⁻·Hᵀ·S⁻¹
```

### 3.4 状态更新

```
x̂ = x̂⁻ + K·ỹ
   = x̂⁻ + K·(z - h(x̂⁻))

含义：在预测值的基础上，根据观测修正
修正量 = K × 新息
```

### 3.5 协方差更新

```
标准形式：P = (I - K·H)·P⁻

Joseph形式（数值更稳定）：
P = (I - K·H)·P⁻·(I - K·H)ᵀ + K·R·Kᵀ
```

### 3.6 H矩阵（观测雅可比）的来源

```
H = ∂h/∂x |_{x̂⁻}

即：非线性观测函数 h 对状态 x 的偏导数矩阵

对于状态 x = [x₁, x₂, ..., xₙ]ᵀ 和观测 z = [z₁, z₂, ..., zₘ]ᵀ：

H[i][j] = ∂hᵢ/∂xⱼ |_{x̂⁻}
```

---

## 四、完整EKF方程总结

```
初始化：x̂(0), P(0)

预测（Prediction）：
    ① x̂⁻ = f(x̂(k-1), u(k-1))              状态预测（非线性函数）
    ② F = ∂f/∂x |_{x̂(k-1)}                  计算状态转移雅可比
    ③ P⁻ = F·P(k-1)·Fᵀ + Q                   协方差预测

更新（Update）：
    ④ H = ∂h/∂x |_{x̂⁻}                      计算观测雅可比
    ⑤ ỹ = z(k) - h(x̂⁻)                     计算新息（非线性函数）
    ⑥ S = H·P⁻·Hᵀ + R                        新息协方差
    ⑦ K = P⁻·Hᵀ·S⁻¹                          卡尔曼增益
    ⑧ x̂ = x̂⁻ + K·ỹ                          状态更新
    ⑨ P = (I - K·H)·P⁻                       协方差更新
```

---

## 五、对比：标准KF vs EKF

| 步骤 | 标准KF | EKF |
|------|--------|-----|
| 状态预测 | x̂⁻ = A·x̂ + B·u | x̂⁻ = f(x̂, u) |
| 雅可比 | F = A（常数） | F = ∂f/∂x（每步重新计算） |
| 协方差预测 | P⁻ = APAᵀ + Q | P⁻ = FPFᵀ + Q |
| 期望观测 | ẑ = H·x̂⁻ | ẑ = h(x̂⁻) |
| 雅可比 | H = H（常数） | H = ∂h/∂x（每步重新计算） |
| 新息 | ỹ = z - Hx̂⁻ | ỹ = z - h(x̂⁻) |
| 增益 | K = P⁻Hᵀ(HP⁻Hᵀ+R)⁻¹ | K = P⁻Hᵀ(HP⁻Hᵀ+R)⁻¹ |

---

## 六、数值示例：一维非线性系统

```
非线性系统：x(k+1) = x(k) + 0.01·sin(x(k)) + w
非线性观测：z(k) = x(k)² + v

在 x̂ 处线性化：
f(x) = x + 0.01·sin(x)
F = ∂f/∂x = 1 + 0.01·cos(x̂)

h(x) = x²
H = ∂h/∂x = 2·x̂

数值示例（x̂ = 1.0）：
F = 1 + 0.01·cos(1.0) = 1 + 0.01×0.5403 = 1.005403
H = 2×1.0 = 2.0

→ 每步重新计算 F 和 H
→ 它们的值随 x̂ 的变化而变化
```

---

## 七、嵌入式EKF实现框架

```c
#define N 4  // 状态维度
#define M 2  // 观测维度

typedef struct {
    float x[N];          // 状态向量
    float P[N][N];       // 协方差矩阵
    float Q[N][N];       // 过程噪声
    float R[M][M];       // 观测噪声
} ekf_state_t;

// 非线性状态转移函数
void state_transition(float x_out[], float x[], float u) {
    // 例：x = [pos, vel, acc_bias, gyro_bias]
    x_out[0] = x[0] + x[1] * DT;              // 位置 += 速度×dt
    x_out[1] = x[1] + (u - x[2]) * DT;         // 速度 += (加速度-零偏)×dt
    x_out[2] = x[2];                            // 加速度零偏不变
    x_out[3] = x[3];                            // 陀螺仪零偏不变
}

// 状态转移雅可比
void state_jacobian(float F[N][N], float x[], float u) {
    // 初始化为单位矩阵
    for (int i = 0; i < N; i++)
        for (int j = 0; j < N; j++)
            F[i][j] = (i == j) ? 1.0f : 0.0f;

    // 填充非零偏导数
    F[0][1] = DT;      // ∂pos'/∂vel
    F[1][2] = -DT;     // ∂vel'/∂acc_bias
}

// 非线性观测函数
void measurement_function(float z_out[], float x[]) {
    z_out[0] = x[0];    // 观测位置
    z_out[1] = x[1];    // 观测速度
}

// 观测雅可比
void measurement_jacobian(float H[M][N], float x[]) {
    for (int i = 0; i < M; i++)
        for (int j = 0; j < N; j++)
            H[i][j] = 0.0f;

    H[0][0] = 1.0f;    // ∂z₁/∂pos
    H[1][1] = 1.0f;    // ∂z₂/∂vel
}

// EKF预测步
void ekf_predict(ekf_state_t *ekf, float u) {
    float x_new[N], F[N][N];

    // ① 状态预测（非线性函数）
    state_transition(x_new, ekf->x, u);

    // ② 计算雅可比F
    state_jacobian(F, ekf->x, u);

    // ③ 协方差预测：P⁻ = F·P·Fᵀ + Q
    // （标准矩阵运算，与多维KF相同）
    float FP[N][N], P_new[N][N];
    for (int i = 0; i < N; i++)
        for (int j = 0; j < N; j++) {
            FP[i][j] = 0;
            for (int k = 0; k < N; k++)
                FP[i][j] += F[i][k] * ekf->P[k][j];
        }
    for (int i = 0; i < N; i++)
        for (int j = 0; j < N; j++) {
            P_new[i][j] = ekf->Q[i][j];
            for (int k = 0; k < N; k++)
                P_new[i][j] += FP[i][k] * F[j][k];
        }

    for (int i = 0; i < N; i++) ekf->x[i] = x_new[i];
    for (int i = 0; i < N; i++)
        for (int j = 0; j < N; j++)
            ekf->P[i][j] = P_new[i][j];
}

// EKF更新步
void ekf_update(ekf_state_t *ekf, float z[M]) {
    float H[M][N], z_pred[M], y[M];

    // ④ 计算观测雅可比H
    measurement_jacobian(H, ekf->x);

    // ⑤ 计算期望观测和新息
    measurement_function(z_pred, ekf->x);
    for (int i = 0; i < M; i++)
        y[i] = z[i] - z_pred[i];

    // ⑥ S = H·P⁻·Hᵀ + R
    float S[M][M] = {0};
    for (int i = 0; i < M; i++)
        for (int j = 0; j < M; j++) {
            S[i][j] = ekf->R[i][j];
            for (int k = 0; k < N; k++)
                for (int l = 0; l < N; l++)
                    S[i][j] += H[i][k] * ekf->P[k][l] * H[j][l];
        }

    // ⑦ K = P⁻·Hᵀ·S⁻¹
    float K[N][M] = {0};
    for (int i = 0; i < N; i++)
        for (int j = 0; j < M; j++) {
            float tmp = 0;
            for (int k = 0; k < N; k++)
                tmp += ekf->P[i][k] * H[j][k];
            K[i][j] = tmp / S[0][0];  // 简化：M=1时
        }

    // ⑧ 状态更新
    for (int i = 0; i < N; i++)
        ekf->x[i] += K[i][0] * y[0];

    // ⑨ 协方差更新
    float P_new[N][N];
    for (int i = 0; i < N; i++)
        for (int j = 0; j < N; j++) {
            P_new[i][j] = -K[i][0] * H[0][j];
            if (i == j) P_new[i][j] += 1.0f;
        }

    float P_tmp[N][N];
    for (int i = 0; i < N; i++)
        for (int j = 0; j < N; j++) {
            P_tmp[i][j] = 0;
            for (int k = 0; k < N; k++)
                P_tmp[i][j] += P_new[i][k] * ekf->P[k][j];
        }

    for (int i = 0; i < N; i++)
        for (int j = 0; j < N; j++)
            ekf->P[i][j] = P_tmp[i][j];
}
```

---

## 八、EKF的局限性

### 8.1 线性化误差

```
EKF只使用一阶泰勒展开，忽略了高阶项

当状态偏离估计值较大时，线性近似不准确
→ 可能导致滤波器发散

解决方案：
1. 更频繁的更新（减小预测步长）
2. 使用UKF（无迹卡尔曼滤波）
3. 使用粒子滤波
```

### 8.2 雅可比计算

```
EKF需要在每步计算雅可比矩阵

解析雅可比：精确但需要手工推导
数值雅可比：通用但计算量大（n+1次函数评估）

嵌入式优化：
1. 预计算雅可比（如果F/H不依赖于x）
2. 利用稀疏性（跳过零元素）
3. 查表法（对于三角函数等）
```

---

## 九、总结

### 9.1 EKF与标准KF的关系

```
EKF = 标准KF + 非线性函数 + 雅可比矩阵

标准KF是EKF在系统线性时的特例
EKF是标准KF在系统非线性时的扩展
```

### 9.2 F和H矩阵的来源

| 矩阵 | 来源 | 含义 |
|------|------|------|
| F = ∂f/∂x | 状态转移函数的雅可比 | 系统动态的线性近似 |
| H = ∂h/∂x | 观测函数的雅可比 | 传感器模型的线性近似 |

### 9.3 下一步学习

掌握了EKF的完整推导后，下一步我们将学习**IMU姿态解算中的EKF**——将EKF应用于实际的姿态估计问题。

**→ 下一章：[IMU姿态解算中的EKF](13-imu-attitude-ekf.md)**

---

**上一章：** [雅可比矩阵详解 →](11-jacobian-matrix.md)
