# SLAM中的EKF：同时定位与建图

> **适用人群：** 嵌入式工程师、机器人开发者、SLAM学习者
>
> **前置要求：** EKF推导、传感器模型、矩阵运算
>
> **学习目标：** 掌握EKF-SLAM的完整推导——状态设计、运动模型、观测模型、复杂度分析

---

## 一、SLAM问题概述

### 1.1 什么是SLAM

```
SLAM = Simultaneous Localization and Mapping
     = 同时定位与建图

问题：机器人在未知环境中，如何同时：
    1. 确定自身位置（Localization）
    2. 构建环境地图（Mapping）

这是机器人领域最经典的问题之一
```

### 1.2 为什么SLAM困难

```
鸡生蛋问题：
    要定位，需要知道地图
    要建图，需要知道位置

解决方案：概率推断
    同时估计位置和地图
    用概率分布描述不确定性
    EKF 是最经典的解决方案之一
```

### 1.3 SLAM的组成部分

```
机器人状态（Robot Pose）：
    位置：p = [x, y]ᵀ 或 [x, y, z]ᵀ
    姿态：θ 或 四元数 q

地图特征（Landmarks）：
    f₁ = [m₁_x, m₁_y]ᵀ  第1个特征点位置
    f₂ = [m₂_x, m₂_y]ᵀ  第2个特征点位置
    ...
    fₙ = [mₙ_x, mₙ_y]ᵀ  第N个特征点位置

传感器观测：
    测量到特征点的距离和方位
```

---

## 二、EKF-SLAM状态设计

### 2.1 完整状态向量

```
状态 = 机器人位姿 + 所有地图特征

x = [x_robot, y_robot, θ_robot,      机器人位姿（3维）
     m₁_x, m₁_y,                    特征1位置（2维）
     m₂_x, m₂_y,                    特征2位置（2维）
     ...
     mₙ_x, mₙ_y]                    特征N位置（2维）

总维度：3 + 2N（N个特征点）
```

### 2.2 协方差矩阵结构

```
P = ┌                      ┐
    │ P_rr    P_rm₁  P_rm₂ │   机器人-特征相关性
    │ P_m₁r   P_m₁m₁ P_m₁m₂│   特征-特征相关性
    │ P_m₂r   P_m₂m₁ P_m₂m₂│
    └                      ┘

关键观察：
    1. 特征点之间初始不相关（P_mi_mj = 0, i≠j）
    2. 但观测后会变得相关！（因为观测使它们与机器人位姿相关）
    3. 这就是SLAM中"相关性传播"的核心
```

---

## 三、运动模型

### 3.1 机器人运动方程

```
差分驱动机器人：
    x(k+1) = x(k) + v·cos(θ)·Δt
    y(k+1) = y(k) + v·sin(θ)·Δt
    θ(k+1) = θ(k) + ω·Δt

其中：
    v = 线速度（已知控制输入）
    ω = 角速度（已知控制输入）
    Δt = 时间步长

矩阵形式（非线性）：
x(k+1) = f(x(k), u(k)) + w(k)
```

### 3.2 运动雅可比

```
F = ∂f/∂x_robot = ┌                      ┐
                   │ 1  0  -v·sin(θ)·Δt   │
                   │ 0  1   v·cos(θ)·Δt   │
                   │ 0  0        1         │
                   └                      ┘

注意：只有机器人位姿相关的部分有非零偏导数
特征点位置不变（F中对应行为零）
```

### 3.3 过程噪声

```
Q = ┌                                    ┐
    │ σ²_v·Δt²·cos²θ + σ²_ω²·Δt²·sin²θ  ... │
    │              ...                     │
    │ σ²_v·Δt²   0           0            │
    │ 0           σ²_v·Δt²   0            │
    │ 0           0           σ²_ω·Δt²    │
    └                                    ┘
```

---

## 四、观测模型

### 4.1 观测方程

```
传感器测量到特征点的距离 r 和方位 φ：

z = [r, φ]ᵀ

观测方程：
r = √((m_x - x)² + (m_y - y)²) + noise_r
φ = atan2(m_y - y, m_x - x) - θ + noise_φ

这是一个非线性函数！
```

### 4.2 观测雅可比

```
对于特征点 j 的观测：

H_j = ∂z/∂x = [∂r/∂x  ∂r/∂y  ∂r/∂θ  ... ∂r/∂m_jx  ∂r/∂m_jy  ...]
               [∂φ/∂x  ∂φ/∂y  ∂φ/∂θ  ... ∂φ/∂m_jx  ∂φ/∂m_jy  ...]

计算：
    dx = m_jx - x
    dy = m_jy - y
    r = √(dx² + dy²)

    ∂r/∂x = -dx/r      ∂r/∂m_jx = dx/r
    ∂r/∂y = -dy/r      ∂r/∂m_jy = dy/r
    ∂r/∂θ = 0
    ∂φ/∂x = dy/r²      ∂φ/∂m_jx = -dy/r²
    ∂φ/∂y = -dx/r²     ∂φ/∂m_jy = dx/r²
    ∂φ/∂θ = -1

    对其他特征点的偏导数 = 0
```

---

## 五、EKF-SLAM完整流程

### 5.1 初始化

```
初始状态：x = [x₀, y₀, θ₀]ᵀ（机器人位姿）
初始协方差：P = diag(σ²_x, σ²_y, σ²_θ)
地图：空
```

### 5.2 预测步

```
1. 用运动模型预测新位姿：
    x̂⁻ = f(x̂, u)

2. 计算运动雅可比 F

3. 协方差预测：
    P⁻ = F·P·Fᵀ + Q

4. 特征点状态不变（P中对应行列不变）
```

### 5.3 数据关联

```
将观测与已知特征匹配：
    对于每个观测 z，找到最可能对应的特征点 m_j

方法：
    1. 最近邻匹配
    2. 概率数据关联
    3. 匈牙利算法（最优匹配）
```

### 5.4 更新步

```
情况1：观测到已知特征
    1. 计算观测雅可比 H_j
    2. 新息：ỹ = z - h(x̂⁻, m_j)
    3. S = H_j·P⁻·H_jᵀ + R
    4. K = P⁻·H_jᵀ·S⁻¹
    5. x̂ = x̂⁻ + K·ỹ
    6. P = (I - K·H_j)·P⁻

情况2：观测到新特征
    1. 将新特征加入状态向量
    2. 扩展状态维度
    3. 扩展协方差矩阵（新行/列为零）
    4. 用第一次观测初始化特征位置
```

### 5.5 特征初始化

```
从第一次观测计算特征位置：

m_j_x = x + r·cos(θ + φ)
m_j_y = y + r·sin(θ + φ)

扩展状态向量：
x_new = [x; m_j] = [x; y; θ; m_j_x; m_j_y]

扩展协方差矩阵：
P_new = ┌         ┐
        │ P   0   │
        │ 0   P_init│
        └         ┘

P_init = 初始特征位置的不确定性
```

---

## 六、EKF-SLAM的C语言实现

```c
#include <math.h>
#include <stdio.h>

#define MAX_LANDMARKS 50
#define STATE_DIM 3  // 机器人位姿维度
#define LM_DIM 2     // 每个特征点维度

typedef struct {
    float x, y, theta;          // 机器人位姿
    float landmarks[MAX_LANDMARKS][LM_DIM];  // 特征点位置
    float P[STATE_DIM + MAX_LANDMARKS*LM_DIM][STATE_DIM + MAX_LANDMARKS*LM_DIM];  // 协方差
    int num_landmarks;
    float Q[3][3];  // 运动噪声
    float R[2][2];  // 观测噪声
} ekf_slam_t;

// 预测步
void slam_predict(ekf_slam_t *slam, float v, float omega, float dt) {
    float c = cosf(slam->theta);
    float s = sinf(slam->theta);

    // 位姿更新
    slam->x += v * c * dt;
    slam->y += v * s * dt;
    slam->theta += omega * dt;

    // 运动雅可比 F_robot（3×3）
    float F_r[3][3] = {
        {1, 0, -v*s*dt},
        {0, 1,  v*c*dt},
        {0, 0,  1}
    };

    // 协方差更新：只更新机器人位姿相关部分
    int n = STATE_DIM + slam->num_landmarks * LM_DIM;

    // 简化：P_robot = F_r · P_robot · F_r^T + Q
    float P_new[3][3] = {0};
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) {
            for (int k = 0; k < 3; k++)
                for (int l = 0; l < 3; l++)
                    P_new[i][j] += F_r[i][k] * slam->P[k][l] * F_r[j][l];
            P_new[i][j] += slam->Q[i][j];
        }

    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            slam->P[i][j] = P_new[i][j];

    // 特征点相关性传播
    for (int lm = 0; lm < slam->num_landmarks; lm++) {
        int idx = STATE_DIM + lm * LM_DIM;
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < LM_DIM; j++) {
                float tmp = 0;
                for (int k = 0; k < 3; k++)
                    tmp += F_r[i][k] * slam->P[k][idx+j];
                slam->P[i][idx+j] = tmp;
                slam->P[idx+j][i] = tmp;  // 对称
            }
    }
}

// 更新步（观测到已知特征）
void slam_update_landmark(ekf_slam_t *slam, int lm_id,
                          float measured_range, float measured_bearing) {
    float lx = slam->landmarks[lm_id][0];
    float ly = slam->landmarks[lm_id][1];

    float dx = lx - slam->x;
    float dy = ly - slam->y;
    float range = sqrtf(dx*dx + dy*dy);
    float bearing = atan2f(dy, dx) - slam->theta;

    // 新息
    float y[2] = {
        measured_range - range,
        measured_bearing - bearing
    };

    // 观测雅可比 H（2×n）
    int n = STATE_DIM + slam->num_landmarks * LM_DIM;
    float H[2][STATE_DIM + LM_DIM] = {0};

    // 对机器人位姿的偏导数
    H[0][0] = -dx/range;  // ∂r/∂x
    H[0][1] = -dy/range;  // ∂r/∂y
    H[0][2] = 0;          // ∂r/∂θ
    H[1][0] = dy/(range*range);   // ∂φ/∂x
    H[1][1] = -dx/(range*range);  // ∂φ/∂y
    H[1][2] = -1;                 // ∂φ/∂θ

    // 对特征点的偏导数
    H[0][3] = dx/range;   // ∂r/∂lx
    H[0][4] = dy/range;   // ∂r/∂ly
    H[1][3] = -dy/(range*range);  // ∂φ/∂lx
    H[1][4] = dx/(range*range);   // ∂φ/∂ly

    // S = H·P·H^T + R
    float S[2][2] = {0};
    for (int i = 0; i < 2; i++)
        for (int j = 0; j < 2; j++) {
            S[i][j] = slam->R[i][j];
            for (int k = 0; k < n; k++)
                for (int l = 0; l < n; l++)
                    S[i][j] += H[i][k] * slam->P[k][l] * H[j][l];
        }

    // K = P·H^T·S^{-1}
    // 简化：使用2×2矩阵求逆
    float det = S[0][0]*S[1][1] - S[0][1]*S[1][0];
    if (fabsf(det) < 1e-10f) return;
    float S_inv[2][2] = {
        {S[1][1]/det, -S[0][1]/det},
        {-S[1][0]/det, S[0][0]/det}
    };

    float K[n][2];
    for (int i = 0; i < n; i++)
        for (int j = 0; j < 2; j++) {
            K[i][j] = 0;
            for (int k = 0; k < n; k++)
                for (int l = 0; l < 2; l++)
                    K[i][j] += slam->P[i][k] * H[l][k] * S_inv[l][j];
        }

    // 状态更新
    // ... (标准EKF更新)
}
```

---

## 七、EKF-SLAM的复杂度分析

### 7.1 计算复杂度

| 操作 | 复杂度 | 说明 |
|------|--------|------|
| 预测步 | O(n²) | n = 状态维度 |
| 更新步（单特征） | O(n²) | 矩阵运算 |
| 更新步（m个特征） | O(m·n²) | 逐个特征更新 |
| 总复杂度 | O(m·n²) | m = 观测数 |

其中 n = 3 + 2N（N个特征点）

### 7.2 存储复杂度

| 存储项 | 大小 | 说明 |
|--------|------|------|
| 状态向量 | O(N) | 3 + 2N |
| 协方差矩阵 | O(N²) | (3+2N)×(3+2N) |
| 雅可比矩阵 | O(N) | 每个特征2×n |

### 7.3 嵌入式挑战

```
问题1：内存
    50个特征点：状态维度 = 103，协方差矩阵 = 103×103×4B ≈ 42KB
    GD32F303只有32KB SRAM → 需要更少的特征点

问题2：计算
    每次更新需要 O(n²) 次浮点乘法
    100Hz更新率 → 需要每10ms完成一次

解决方案：
    1. 限制特征点数量（10-20个）
    2. 使用稀疏矩阵技术
    3. 使用FastSLAM（粒子滤波+EKF）
```

---

## 八、EKF-SLAM的优缺点

### 8.1 优点

```
1. 理论完善：最优估计（在高斯假设下）
2. 实时性好：O(n²) 复杂度，可嵌入式实现
3. 可提供不确定性：协方差矩阵给出置信度
4. 数据关联：可以同时维护多个假设
```

### 8.2 缺点

```
1. 线性化误差：EKF的泰勒展开近似
2. 数据关联困难：错误关联会导致发散
3. 特征初始化：新特征的位置估计可能不准确
4. 维度灾难：特征点多了计算量爆炸
5. 不适合大规模环境：协方差矩阵会变得太大
```

---

## 九、与其他SLAM方法的比较

### 9.1 UKF-SLAM

```
UKF（无迹卡尔曼滤波）用sigma点代替雅可比：
    优点：不需要计算雅可比
    缺点：计算量比EKF大（2n+1个sigma点）

适用：强非线性系统（EKF线性化误差大时）
```

### 9.2 粒子滤波SLAM（FastSLAM）

```
用粒子表示机器人轨迹，每个粒子维护自己的地图：
    优点：可以处理非线性、非高斯
    缺点：计算量大，维度随时间增长

适用：高度非线性/非高斯系统
```

### 9.3 图优化SLAM

```
将SLAM建模为图优化问题：
    节点 = 机器人位姿和特征点
    边 = 运动约束和观测约束

优点：
    1. 全局优化，不会漂移
    2. 可以做回环检测
    3. 精度最高

缺点：
    1. 计算量大（稀疏矩阵求解）
    2. 不适合实时嵌入式

适用：离线建图、高精度应用
```

### 9.4 方法对比

| 方法 | 精度 | 实时性 | 嵌入式友好 | 非线性处理 |
|------|------|--------|-----------|-----------|
| EKF-SLAM | 中 | 好 | 好 | 线性化近似 |
| UKF-SLAM | 中高 | 中 | 中 | sigma点近似 |
| FastSLAM | 中 | 中 | 差 | 粒子近似 |
| 图优化 | 高 | 差 | 差 | 全局优化 |

---

## 十、总结

### 10.1 核心要点

| 概念 | 内容 |
|------|------|
| 状态 | 机器人位姿 + 地图特征位置 |
| 预测 | 运动模型 + 协方差传播 |
| 更新 | 观测模型 + 新息修正 |
| 复杂度 | O(m·n²)，n=3+2N |
| 优点 | 实时性好，理论完善 |
| 缺点 | 维度灾难，线性化误差 |

### 10.2 嵌入式建议

```
1. 限制特征点数量（10-20个）
2. 使用稀疏矩阵存储
3. 只更新受影响的协方差元素
4. 考虑使用EKF-SLAM的简化版本
5. 在GD32F303上，10-15个特征点是可行的
```

### 10.3 整个学习路线总结

```
向量基础 → 矩阵基础 → 线性变换 → 特征值
    ↓
状态空间模型 → 离散化 → 概率论基础
    ↓
标准卡尔曼滤波 → 多维KF
    ↓
多元微积分 → 雅可比矩阵 → EKF推导
    ↓
IMU姿态EKF → GPS/IMU融合 → SLAM中的EKF

→ 您已经建立了完整的卡尔曼滤波知识体系！
```

---

**上一章：** [GPS+IMU扩展卡尔曼滤波融合 →](14-gps-imu-fusion.md)
