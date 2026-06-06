# GPS+IMU扩展卡尔曼滤波融合：从无人机案例出发

> **适用人群：** 嵌入式工程师、无人机/机器人开发者
>
> **前置要求：** EKF推导、IMU姿态估计、坐标变换
>
> **学习目标：** 掌握GPS+IMU融合的完整EKF设计——状态定义、系统模型、观测模型、雅可比推导

---

## 一、问题背景：为什么需要GPS+IMU融合

### 1.1 传感器特性对比

```
GPS（全球定位系统）：
    优点：绝对位置，无漂移
    缺点：低频(1-10Hz)，噪声大(±2.5m)，更新慢

IMU（惯性测量单元）：
    优点：高频(100-1000Hz)，低噪声，实时响应
    缺点：积分漂移，只能测量相对变化

融合目标：
    高频 + 高精度 + 无漂移
    = GPS提供长期准确的位置
    = IMU提供高频的位置更新
```

### 1.2 无人机应用场景

```
无人机飞行控制需要：
    1. 高精度位置（悬停、航线跟踪）
    2. 高精度速度（风扰动补偿）
    3. 高精度姿态（姿态稳定）

仅用GPS：更新慢(1Hz)，精度差(±2.5m)，无法稳定悬停
仅用IMU：积分漂移，几秒后位置就不准了

解决方案：GPS/INS组合导航，用EKF融合
```

---

## 二、系统建模

### 2.1 状态向量设计

```
完整状态（15维）：

x = [p_x, p_y, p_z,         位置 (3维)
     v_x, v_y, v_z,         速度 (3维)
     φ, θ, ψ,               姿态角 (3维)
     b_ax, b_ay, b_az,      加速度计零偏 (3维)
     b_gx, b_gy, b_gz]      陀螺仪零偏 (3维)
```

### 2.2 简化状态（无人机常用）

```
简化状态（13维）：

x = [p_x, p_y, p_z,         位置
     v_x, v_y, v_z,         速度
     q_w, q_x, q_y, q_z,    姿态四元数
     b_gx, b_gy, b_gz]      陀螺仪零偏

或者进一步简化为（9维，忽略零偏）：
x = [p_x, p_y, p_z, v_x, v_y, v_z, φ, θ, ψ]
```

### 2.3 系统方程（预测模型）

```
连续时间状态方程：

dp/dt = v                                     速度 → 位置
dv/dt = R(q)·(a_meas - b_a) - g + noise       加速度 → 速度
dq/dt = ½·q ⊗ ω̃                               角速度 → 姿态
db_g/dt = w_gyro_bias                          零偏随机游走

其中：
    R(q) = 四元数对应的旋转矩阵
    a_meas = 加速度计测量值
    b_a = 加速度计零偏
    ω̃ = 陀螺仪测量值 - 零偏
    g = [0, 0, 9.81]ᵀ 重力加速度
```

### 2.4 离散化

```
离散时间方程（前向欧拉）：

p(k+1) = p(k) + v(k)·Δt
v(k+1) = v(k) + [R(q)·(a-b_a) - g]·Δt
q(k+1) = q(k) ⊗ Δq((ω-b_g)·Δt)
b_g(k+1) = b_g(k) + w_bg·Δt
```

---

## 三、EKF预测步

### 3.1 状态预测

```
直接用非线性函数计算：

x̂⁻ = f(x̂, u)

其中 u = [a_meas, ω_meas]ᵀ 是IMU测量输入

预测过程：
    1. 用IMU数据计算旋转矩阵R
    2. 将加速度从机体坐标系转到世界坐标系
    3. 积分得到速度和位置
    4. 积分四元数得到新姿态
```

### 3.2 预测雅可比推导

```
状态转移函数 f(x, u)：

f₁ = p + v·Δt                                    位置预测
f₂ = v + (R·(a-b_a) - g)·Δt                     速度预测
f₃ = q ⊗ Δq((ω-b_g)·Δt)                         姿态预测
f₄ = b_g                                         零偏预测

雅可比矩阵 F = ∂f/∂x：

F = ┌                                                 ┐
    │ I₃          I₃·Δt        0₃ₓ₃          0₃ₓ₃     │
    │ 0₃ₓ₃       I₃           -R·[a-b_a]×·Δt -R·Δt    │
    │ 0₃ₓ₃       0₃ₓ₃         ½·Ω((ω-b_g)·Δt)  -½·Δt │
    │ 0₃ₓ₃       0₃ₓ₃         0₃ₓ₃          I₃        │
    └                                                 ┘

其中：
    [a-b_a]× = (a-b_a)的反对称矩阵（叉积矩阵）
    Ω(ω) = 四元数乘法的雅可比矩阵
```

### 3.3 过程噪声协方差 Q

```
Q = diag(σ²_p, σ²_p, σ²_p,     位置噪声（很小）
         σ²_v, σ²_v, σ²_v,     速度噪声（IMU噪声）
         σ²_φ, σ²_θ, σ²_ψ,     姿态噪声（陀螺仪噪声）
         σ²_bg, σ²_bg, σ²_bg)  零偏噪声（随机游走）

σ²_v = σ²_accel · Δt²
σ²_φ = σ²_gyro · Δt²
σ²_bg = σ²_bias · Δt
```

---

## 四、EKF更新步

### 4.1 GPS观测模型

```
GPS测量：位置和速度

z_gps = [p_x, p_y, p_z, v_x, v_y, v_z]ᵀ

观测方程：
h(x) = [p_x, p_y, p_z, v_x, v_y, v_z]ᵀ

这个函数是线性的（直接读取状态）：
H = [I₃  0₃  0₃  0₃  0₃]    6×15矩阵
    [0₃  I₃  0₃  0₃  0₃]

但GPS通常只提供位置（不含速度），则：
H = [I₃  0₃  0₃  0₃  0₃]    3×15矩阵
```

### 4.2 GPS观测噪声

```
R_gps = diag(σ²_gps_x, σ²_gps_y, σ²_gps_z)

σ_gps ≈ 2.5m（民用GPS典型精度）
σ²_gps ≈ 6.25 m²

如果GPS提供速度：
R_gps = diag(σ²_gps_pos, σ²_gps_pos, σ²_gps_pos,
             σ²_gps_vel, σ²_gps_vel, σ²_gps_vel)
```

### 4.3 更新过程

```
1. 新息：ỹ = z_gps - h(x̂⁻)
2. S = H·P⁻·Hᵀ + R_gps
3. K = P⁻·Hᵀ·S⁻¹
4. x̂ = x̂⁻ + K·ỹ
5. P = (I - K·H)·P⁻

对于四元数，更新后需要归一化：
q = q / ||q||
```

---

## 五、完整EKF-GPS/INS实现

```c
#include <math.h>

#define N 13  // 状态维度
#define DT 0.01f

typedef struct {
    float p[3];    // 位置
    float v[3];    // 速度
    float q[4];    // 四元数 [w,x,y,z]
    float bg[3];   // 陀螺仪零偏
} gps_ins_state_t;

typedef struct {
    gps_ins_state_t x;
    float P[N][N];
    float Q[N][N];
    float R_gps[3][3];
} gps_ins_ekf_t;

// 从角速度计算增量四元数
void delta_quat(float gx, float gy, float gz, float dt, float dq[4]) {
    float theta = sqrtf(gx*gx + gy*gy + gz*gz) * dt;
    if (theta > 1e-6f) {
        float half = theta * 0.5f;
        float s = sinf(half) / theta;
        dq[0] = cosf(half);
        dq[1] = gx * dt * s;
        dq[2] = gy * dt * s;
        dq[3] = gz * dt * s;
    } else {
        dq[0] = 1.0f;
        dq[1] = gx * dt * 0.5f;
        dq[2] = gy * dt * 0.5f;
        dq[3] = gz * dt * 0.5f;
    }
}

// 四元数乘法
void quat_mul(float a[4], float b[4], float c[4]) {
    c[0] = a[0]*b[0] - a[1]*b[1] - a[2]*b[2] - a[3]*b[3];
    c[1] = a[0]*b[1] + a[1]*b[0] + a[2]*b[3] - a[3]*b[2];
    c[2] = a[0]*b[2] - a[1]*b[3] + a[2]*b[0] + a[3]*b[1];
    c[3] = a[0]*b[3] + a[1]*b[2] - a[2]*b[1] + a[3]*b[0];
}

// 四元数归一化
void quat_norm(float q[4]) {
    float n = sqrtf(q[0]*q[0]+q[1]*q[1]+q[2]*q[2]+q[3]*q[3]);
    if (n > 1e-6f) { q[0]/=n; q[1]/=n; q[2]/=n; q[3]/=n; }
}

// 四元数转旋转矩阵
void quat_to_R(float q[4], float R[3][3]) {
    float w=q[0],x=q[1],y=q[2],z=q[3];
    R[0][0]=1-2*(y*y+z*z); R[0][1]=2*(x*y-w*z);   R[0][2]=2*(x*z+w*y);
    R[1][0]=2*(x*y+w*z);   R[1][1]=1-2*(x*x+z*z); R[1][2]=2*(y*z-w*x);
    R[2][0]=2*(x*z-w*y);   R[2][1]=2*(y*z+w*x);   R[2][2]=1-2*(x*x+y*y);
}

// EKF预测步
void gps_ins_predict(gps_ins_ekf_t *ekf, float ax, float ay, float az,
                     float gx, float gy, float gz) {
    float R[3][3];
    quat_to_R(ekf->x.q, R);

    // 机体加速度转到世界坐标系，去除零偏和重力
    float a_body[3] = {ax - ekf->x.bg[0], ay - ekf->x.bg[1], az - ekf->x.bg[2]};
    float a_world[3];
    for (int i = 0; i < 3; i++) {
        a_world[i] = 0;
        for (int j = 0; j < 3; j++) a_world[i] += R[i][j] * a_body[j];
    }
    a_world[2] -= 9.81f;  // 去除重力

    // 位置和速度积分
    for (int i = 0; i < 3; i++) {
        ekf->x.p[i] += ekf->x.v[i] * DT + 0.5f * a_world[i] * DT * DT;
        ekf->x.v[i] += a_world[i] * DT;
    }

    // 姿态积分
    float dq[4];
    delta_quat(gx, gy, gz, DT, dq);
    float q_new[4];
    quat_mul(ekf->x.q, dq, q_new);
    for (int i = 0; i < 4; i++) ekf->x.q[i] = q_new[i];
    quat_norm(ekf->x.q);

    // 协方差预测（简化：只做加法）
    for (int i = 0; i < N; i++)
        for (int j = 0; j < N; j++)
            ekf->P[i][j] += ekf->Q[i][j] * DT;
}

// EKF更新步（GPS观测）
void gps_ins_update_gps(gps_ins_ekf_t *ekf, float gps_p[3]) {
    // 观测雅可比 H（3×13）
    float H[3][N] = {0};
    H[0][0] = 1; H[1][1] = 1; H[2][2] = 1;  // 位置观测

    // 新息
    float y[3];
    for (int i = 0; i < 3; i++)
        y[i] = gps_p[i] - ekf->x.p[i];

    // S = H·P·Hᵀ + R
    float S[3][3] = {0};
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) {
            S[i][j] = ekf->R_gps[i][j];
            for (int k = 0; k < N; k++)
                S[i][j] += H[i][k] * ekf->P[k][j];
        }

    // K = P·Hᵀ·S⁻¹
    float K[N][3] = {0};
    for (int i = 0; i < N; i++)
        for (int j = 0; j < 3; j++)
            for (int k = 0; k < N; k++)
                K[i][j] += ekf->P[i][k] * H[j][k];

    // 简化S⁻¹（假设对角）
    for (int i = 0; i < N; i++)
        for (int j = 0; j < 3; j++)
            K[i][j] /= S[j][j];

    // 状态更新
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            ekf->x.p[i] += K[i][j] * y[j];

    // 协方差更新
    float P_new[N][N];
    for (int i = 0; i < N; i++)
        for (int j = 0; j < N; j++) {
            P_new[i][j] = ekf->P[i][j];
            for (int k = 0; k < 3; k++)
                for (int l = 0; l < N; l++)
                    P_new[i][j] -= K[i][k] * H[k][l] * ekf->P[l][j];
        }
    for (int i = 0; i < N; i++)
        for (int j = 0; j < N; j++)
            ekf->P[i][j] = P_new[i][j];
}
```

---

## 六、总结

### 6.1 核心设计要点

| 组件 | 选择 | 原因 |
|------|------|------|
| 状态 | 位置+速度+姿态+零偏 | 完整的导航信息 |
| 预测 | IMU积分 | 高频(100-1000Hz) |
| 更新 | GPS位置 | 绝对参考，无漂移 |
| 雅可比 | 解析推导 | 精确，高效 |

### 6.2 下一步学习

GPS+IMU融合是EKF的经典应用。下一步我们将学习**SLAM中的EKF**——在未知环境中同时定位和建图。

**→ 下一章：[SLAM中的EKF](15-ekf-slam.md)**

---

**上一章：** [IMU姿态解算中的EKF →](13-imu-attitude-ekf.md)
