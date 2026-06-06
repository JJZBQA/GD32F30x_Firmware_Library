# IMU姿态解算中的EKF：从欧拉角到四元数

> **适用人群：** 嵌入式工程师、无人机/机器人开发者
>
> **前置要求：** EKF推导、旋转矩阵、基本姿态概念
>
> **学习目标：** 掌握IMU姿态估计中EKF的完整设计——状态选择、预测模型、观测模型、雅可比推导

---

## 一、姿态表示：欧拉角、旋转矩阵、四元数

### 1.1 欧拉角（Euler Angles）

```
用三个角度描述姿态：
    Roll (φ)：绕x轴旋转（横滚）
    Pitch (θ)：绕y轴旋转（俯仰）
    Yaw (ψ)：绕z轴旋转（偏航）

优点：直观，容易理解
缺点：万向锁（Gimbal Lock）
    当 Pitch = ±90° 时，Roll 和 Yaw 无法区分
    → 失去一个自由度
```

### 1.2 旋转矩阵（DCM）

```
用 3×3 矩阵描述姿态：
    R = [r₁₁ r₁₂ r₁₃; r₂₁ r₂₂ r₂₃; r₃₁ r₃₂ r₃₃]

优点：无万向锁，可以直接用于坐标变换
缺点：9个参数（冗余），需要保持正交性（R·Rᵀ = I）
```

### 1.3 四元数（Quaternion）

```
用四个数描述姿态：
    q = [q_w, q_x, q_y, q_z]ᵀ = [w, x, y, z]ᵀ

约束：||q|| = 1（单位四元数）

优点：
    1. 无万向锁
    2. 只有4个参数（最少的无冗余表示）
    3. 数值稳定（不需要保持正交性）
    4. 计算效率高（比旋转矩阵快）

缺点：不直观，难以理解
```

### 1.4 为什么EKF中用四元数

```
1. 四元数只有4个参数，EKF状态维度小
2. 无万向锁，任何姿态都能表示
3. 数值稳定性好，适合嵌入式
4. 四元数乘法是解析的，雅可比容易推导

代价：需要处理四元数的单位约束（||q|| = 1）
解决方案：使用误差状态EKF（Error-State KF）
```

---

## 二、IMU姿态估计问题

### 2.1 传感器配置

```
BMI323 IMU提供：
    加速度计：a = [ax, ay, az]ᵀ（测量比力，含重力）
    陀螺仪：ω = [ωx, ωy, ωz]ᵀ（测量角速度）

目标：从 a 和 ω 估计姿态 q
```

### 2.2 物理模型

```
陀螺仪积分：q(k+1) = q(k) ⊗ Δq(ω·dt)
    ⊗ = 四元数乘法
    Δq = 由角速度计算的旋转四元数

加速度计修正：当设备静止时，加速度计测量重力方向
    重力在世界坐标系中：g = [0, 0, 9.81]ᵀ
    重力在机体坐标系中：a_body = R(q)·g
    如果估计准确：a_body ≈ R(q̂)·g
```

---

## 三、EKF状态设计

### 3.1 四元数状态

```
状态：x = [q_w, q_x, q_y, q_z]ᵀ

问题：四元数有约束 ||q|| = 1
     直接估计4个参数会破坏约束

解决方案1：归一化
    每步更新后，将四元数归一化：
    q = q / ||q||

解决方案2：误差状态EKF（推荐）
    状态：x = [δθ_x, δθ_y, δθ_z]ᵀ（3维）
    代表姿态误差（小角度近似）
    修正：q̂ = q̂ ⊗ exp(δθ/2)
```

### 3.2 误差状态EKF

```
全状态：q（四元数，4维）
误差状态：δθ = [δθ_x, δθ_y, δθ_z]ᵀ（3维，旋转误差）

EKF只估计误差状态δθ
每步更新后，用δθ修正全状态q

优点：
    1. 无约束问题（δθ可以是任意值）
    2. 状态维度小（3维而不是4维）
    3. 数值更稳定
```

---

## 四、预测模型

### 4.1 陀螺仪积分

```
角速度：ω = [ωx, ωy, ωz]ᵀ

四元数微分方程：
    q̇ = ½·q ⊗ ω̃

其中 ω̃ = [0, ωx, ωy, ωz]ᵀ 是角速度的四元数形式

离散化：
    q(k+1) = q(k) ⊗ Δq(ω·Δt)

Δq 的计算：
    θ = |ω|·Δt（旋转角度）
    n = ω/|ω|（旋转轴，单位向量）
    Δq = [cos(θ/2), n·sin(θ/2)]ᵀ
```

### 4.2 误差状态预测模型

```
误差状态的预测方程：
    δθ(k+1) = δθ(k) + w

其中 w ~ N(0, Q) 是陀螺仪噪声

过程噪声 Q：
    Q = σ²_gyro · Δt · I₃

    σ²_gyro = 陀螺仪噪声密度
    Δt = 采样周期
    I₃ = 3×3单位矩阵
```

### 4.3 预测雅可比

```
误差状态预测是线性的（δθ不变）：
    F = ∂f/∂δθ = I₃（单位矩阵）

实际的非线性发生在用δθ修正四元数时：
    q̂ = q̂ ⊗ exp(δθ/2)
```

---

## 五、观测模型

### 5.1 加速度计观测

```
观测方程：a_body = R(q)·g_world + noise

非线性：R(q) 是四元数的非线性函数

在 q̂ 处线性化：
a_body ≈ R(q̂)·g + H·δθ

其中 H = ∂a_body/∂δθ 是观测雅可比
```

### 5.2 观测雅可比推导

```
加速度计观测：
a_body = R(q)·g

误差状态修正：
q̂_true = q̂ ⊗ exp(δθ/2) ≈ q̂ ⊗ [1, δθ/2]ᵀ

线性化：
R(q̂_true)·g ≈ R(q̂)·g + R(q̂)·[δθ×]·g

其中 [δθ×] 是δθ的反对称矩阵（叉积矩阵）

观测雅可比：
H = ∂a_body/∂δθ = -R(q̂)·[g×]

其中 [g×] 是重力向量g的反对称矩阵：
[g×] = ┌         ┐
       │  0  -gz  gy│
       │  gz   0  -gx│
       │ -gy  gx   0│
       └         ┘
```

### 5.3 只使用加速度计的问题

```
问题：加速度计无法区分重力和运动加速度

当设备加速运动时：
    a_measured = g + a_motion

如果不知道a_motion，就无法正确估计姿态

解决方案：
    1. 假设设备近似静止（简单应用）
    2. 使用磁力计提供额外的参考方向
    3. 结合GPS/速度信息估计运动加速度
```

### 5.4 加入磁力计

```
磁力计测量地磁场方向：
    m_body = R(q)·m_world + noise

观测向量：z = [a_body; m_body]
观测函数：h(q) = [R(q)·g; R(q)·m]

雅可比：
H = [-R(q̂)·[g×], -R(q̂)·[m×]]
```

---

## 六、完整EKF-AHRS实现

```c
#include <math.h>

#define DT 0.01f     // 100Hz
#define GYRO_NOISE 0.01f
#define ACCEL_NOISE 0.5f
#define MAG_NOISE 0.3f

// 四元数
typedef struct {
    float w, x, y, z;
} quat_t;

// EKF状态
typedef struct {
    quat_t q;              // 全状态（四元数）
    float delta_theta[3];  // 误差状态
    float P[3][3];         // 误差状态协方差
} ahrs_ekf_t;

// 四元数乘法
quat_t quat_mul(quat_t a, quat_t b) {
    quat_t r;
    r.w = a.w*b.w - a.x*b.x - a.y*b.y - a.z*b.z;
    r.x = a.w*b.x + a.x*b.w + a.y*b.z - a.z*b.y;
    r.y = a.w*b.y - a.x*b.z + a.y*b.w + a.z*b.x;
    r.z = a.w*b.z + a.x*b.y - a.y*b.x + a.z*b.w;
    return r;
}

// 四元数归一化
quat_t quat_normalize(quat_t q) {
    float norm = sqrtf(q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z);
    if (norm > 1e-6f) {
        q.w /= norm; q.x /= norm; q.y /= norm; q.z /= norm;
    }
    return q;
}

// 从角速度计算旋转四元数
quat_t quat_from_gyro(float gx, float gy, float gz, float dt) {
    float theta = sqrtf(gx*gx + gy*gy + gz*gz) * dt;
    quat_t q;
    if (theta > 1e-6f) {
        float half_theta = theta * 0.5f;
        float s = sinf(half_theta) / theta;
        q.w = cosf(half_theta);
        q.x = gx * dt * s;
        q.y = gy * dt * s;
        q.z = gz * dt * s;
    } else {
        q.w = 1.0f;
        q.x = gx * dt * 0.5f;
        q.y = gy * dt * 0.5f;
        q.z = gz * dt * 0.5f;
    }
    return q;
}

// 四元数转旋转矩阵
void quat_to_rotation(quat_t q, float R[3][3]) {
    float xx = q.x*q.x, yy = q.y*q.y, zz = q.z*q.z;
    float xy = q.x*q.y, xz = q.x*q.z, yz = q.y*q.z;
    float wx = q.w*q.x, wy = q.w*q.y, wz = q.w*q.z;

    R[0][0] = 1 - 2*(yy+zz);  R[0][1] = 2*(xy-wz);     R[0][2] = 2*(xz+wy);
    R[1][0] = 2*(xy+wz);      R[1][1] = 1 - 2*(xx+zz);  R[1][2] = 2*(yz-wx);
    R[2][0] = 2*(xz-wy);      R[2][1] = 2*(yz+wx);      R[2][2] = 1 - 2*(xx+yy);
}

// EKF预测步：陀螺仪积分
void ahrs_predict(ahrs_ekf_t *ekf, float gx, float gy, float gz) {
    // 四元数积分
    quat_t dq = quat_from_gyro(gx, gy, gz, DT);
    ekf->q = quat_mul(ekf->q, dq);
    ekf->q = quat_normalize(ekf->q);

    // 误差状态预测：δθ不变（假设零偏不变）
    // P不变（假设过程噪声为零，实际应加上Q）
}

// EKF更新步：加速度计修正
void ahrs_update_accel(ahrs_ekf_t *ekf, float ax, float ay, float az) {
    float R[3][3];
    quat_to_rotation(ekf->q, R);

    // 期望观测：重力在机体坐标系中的投影
    float g_body[3];
    g_body[0] = R[0][2] * 9.81f;  // R × [0,0,9.81]ᵀ
    g_body[1] = R[1][2] * 9.81f;
    g_body[2] = R[2][2] * 9.81f;

    // 新息
    float y[3] = {ax - g_body[0], ay - g_body[1], az - g_body[2]};

    // 观测雅可比：H = -R·[g×]
    float gx = 0, gy = 0, gz = 9.81f;
    float H[3][3] = {
        {0, R[0][2]*gz, -R[0][1]*gz},
        {0, R[1][2]*gz, -R[1][1]*gz},
        {0, R[2][2]*gz, -R[2][1]*gz}
    };

    // S = H·P·Hᵀ + R
    float S[3][3] = {0};
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) {
            S[i][j] = (i == j) ? ACCEL_NOISE : 0;
            for (int k = 0; k < 3; k++)
                for (int l = 0; l < 3; l++)
                    S[i][j] += H[i][k] * ekf->P[k][l] * H[j][l];
        }

    // 简化：使用标量增益（假设P是对角的）
    float S_inv = 1.0f / (S[0][0] + S[1][1] + S[2][2]);

    // 状态修正
    for (int i = 0; i < 3; i++) {
        float K_i = ekf->P[i][i] * S_inv;
        ekf->delta_theta[i] += K_i * (y[0] + y[1] + y[2]) / 3.0f;
    }

    // 用δθ修正四元数
    quat_t correction = {
        .w = 1.0f,
        .x = ekf->delta_theta[0] * 0.5f,
        .y = ekf->delta_theta[1] * 0.5f,
        .z = ekf->delta_theta[2] * 0.5f
    };
    ekf->q = quat_mul(ekf->q, correction);
    ekf->q = quat_normalize(ekf->q);

    // 重置误差状态
    for (int i = 0; i < 3; i++) ekf->delta_theta[i] = 0;
}

// 使用示例
void ahrs_demo(void) {
    ahrs_ekf_t ekf = {
        .q = {1, 0, 0, 0},  // 初始姿态：无旋转
        .delta_theta = {0, 0, 0},
        .P = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}
    };

    // 模拟IMU数据
    float gx = 0.01f, gy = 0.0f, gz = 0.0f;  // 微小横滚角速度
    float ax = 0.1f, ay = 0.0f, az = 9.8f;    // 近似水平

    for (int i = 0; i < 1000; i++) {
        ahrs_predict(&ekf, gx, gy, gz);
        ahrs_update_accel(&ekf, ax, ay, az);
    }
}
```

---

## 七、总结

### 7.1 IMU姿态EKF的核心设计

| 组件 | 选择 | 原因 |
|------|------|------|
| 状态表示 | 四元数+误差状态 | 无万向锁，数值稳定 |
| 预测模型 | 陀螺仪积分 | 高频，短期准确 |
| 观测模型 | 加速度计(+磁力计) | 低频，长期准确 |
| 雅可比 | 解析推导 | 精确，计算快 |

### 7.2 下一步学习

掌握了IMU姿态EKF后，下一步我们将学习**GPS+IMU融合**——将姿态信息与位置信息结合。

**→ 下一章：[GPS+IMU扩展卡尔曼滤波融合](14-gps-imu-fusion.md)**

---

**上一章：** [扩展卡尔曼滤波(EKF)完整推导 →](12-ekf-derivation.md)
