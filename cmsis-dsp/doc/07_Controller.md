# 控制器函数 (Controller Functions)

**CMSIS-DSP V1.6.0** — 约 19 个函数，覆盖 PID 控制 / Clarke-Park 变换 / 正余弦联算

---

## 1. PID 控制器

位置式 PID 实现，公式：

```
y[n] = y[n-1] + A0·x[n] + A1·x[n-1] + A2·x[n-2]
```

其中 `A0 = Kp + Ki + Kd`，`A1 = -Kp - 2Kd`，`A2 = Kd`。

### arm_pid_instance_f32 结构体

```c
typedef struct {
    float32_t A0;          // 推导增益 A0 = Kp + Ki + Kd
    float32_t A1;          // 推导增益 A1 = -Kp - 2Kd
    float32_t A2;          // 推导增益 A2 = Kd
    float32_t state[3];    // 状态数组：[x[n-1], x[n-2], y[n-1]]
    float32_t Kp;          // 比例增益
    float32_t Ki;          // 积分增益
    float32_t Kd;          // 微分增益
} arm_pid_instance_f32;
```

Q31 / Q15 变体结构一致，仅数据类型不同。

### arm_pid_init_f32 / arm_pid_reset_f32

#### 原型

```c
void arm_pid_init_f32(arm_pid_instance_f32 *S, int32_t resetStateFlag);
void arm_pid_reset_f32(arm_pid_instance_f32 *S);
```

#### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `S` | in/out | `arm_pid_instance_f32*` | PID 实例指针 |
| `resetStateFlag` | in | `int32_t` | 1 = 清零状态，0 = 保留状态 |

#### 说明

- `init` 根据 `Kp/Ki/Kd` 预计算 `A0/A1/A2`，并根据 `resetStateFlag` 决定是否清零 `state[3]`。
- `reset` 仅将 `state[3]` 清零，不修改增益系数。
- Q31/Q15 变体：`arm_pid_init_q31`、`arm_pid_reset_q31`、`arm_pid_init_q15`、`arm_pid_reset_q15`。

### arm_pid_f32

```c
float32_t arm_pid_f32(arm_pid_instance_f32 *S, float32_t in);
```

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `S` | in/out | `arm_pid_instance_f32*` | PID 实例指针（状态会更新） |
| `in` | in | `float32_t` | 当前误差采样值 e[n] |
| **返回值** | out | `float32_t` | PID 输出控制量 y[n] |

#### 示例代码：位置式 PID 速度控制

```c
#include "arm_math.h"

// PID 参数（通过试凑法或 Ziegler-Nichols 整定）
#define KP  2.5f
#define KI  0.8f
#define KD  0.1f

arm_pid_instance_f32 pid;

void pid_setup(void) {
    pid.Kp = KP;
    pid.Ki = KI;
    pid.Kd = KD;
    // 预计算 A0/A1/A2 并清零状态
    arm_pid_init_f32(&pid, 1);
}

float pid_run(float setpoint, float measurement) {
    float error = setpoint - measurement;
    return arm_pid_f32(&pid, error);
}

// 使用示例（主循环中调用）
// float output = pid_run(1000.0f, current_speed);
// TIM_SetCompare1(TIMER2, (uint32_t)output);
```

#### 注意事项

- 输入 `in` 应传入**误差值** `e[n] = setpoint - measurement`，而非直接传入测量值。
- `arm_pid_f32` 为内联函数（`__STATIC_FORCEINLINE`），无调用开销。
- PID 输出可能发散——建议在外部做输出限幅（anti-windup）。
- 当 `Ki = 0` 时退化为 PD 控制器。

---

### arm_pid_q31 / arm_pid_q15

定点 PID 处理函数，内部使用 64 位累加器保持精度：

```c
q31_t arm_pid_q31(arm_pid_instance_q31 *S, q31_t in);
q15_t arm_pid_q15(arm_pid_instance_q15 *S, q15_t in);
```

- **q31**：输入需缩放 2 位以防累加溢出，内部 2.62 格式累加 → 截断为 1.32 → 饱和为 1.31。
- **q15**：内部 34.30 格式累加 → 截断为 34.15 → 饱和为 1.15。
- 定点参数 `Kp/Ki/Kd` 和输入 `in` 均需转换为对应 Q 格式。

---

## 2. 正余弦联算

同时计算同一角度的正弦和余弦值，利用查表 + 线性插值，比分别调用 `arm_sin_f32` 和 `arm_cos_f32` 更快。

### arm_sin_cos_f32 / arm_sin_cos_q31

#### 原型

```c
void arm_sin_cos_f32(float32_t theta, float32_t *pSinVal, float32_t *pCosVal);
void arm_sin_cos_q31(q31_t theta, q31_t *pSinVal, q31_t *pCosVal);
```

#### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `theta` | in | `float32_t` / `q31_t` | 角度值，单位：**度**（不是弧度！） |
| `pSinVal` | out | `float32_t*` / `q31_t*` | 指向 sin(θ) 输出 |
| `pCosVal` | out | `float32_t*` / `q31_t*` | 指向 cos(θ) 输出 |

#### 重要说明

**theta 的单位是度（degree），不是弧度（radian）！** 例如 `theta = 90.0f` 时 `*pSinVal = 1.0f`，`*pCosVal = 0.0f`。这是 CMSIS-DSP 中极少数角度以度为单位的地方。

#### 示例代码

```c
#include "arm_math.h"
#include <stdio.h>

void demo_sin_cos(void) {
    float32_t sinVal, cosVal;
    float32_t angle;

    for (angle = 0.0f; angle <= 360.0f; angle += 45.0f) {
        arm_sin_cos_f32(angle, &sinVal, &cosVal);
        printf("theta=%.0f°  sin=%f  cos=%f\n", angle, sinVal, cosVal);
    }
}
```

**典型应用**：电机控制中生成 Park/逆 Park 变换所需的 `sinVal` 和 `cosVal`。

---

## 3. Clarke 变换

将三相静止坐标系 (Ia, Ib, Ic) 变换到两相静止坐标系 (Iα, Iβ)。适用于 FOC（磁场定向控制）中的电流采样处理。

**公式**：
```
Iα = Ia
Iβ = (Ia + 2·Ib) / √3
```
（Ic 隐含为 `-Ia - Ib`，不参与计算）

### arm_clarke_f32 / arm_clarke_q31

#### 原型

```c
void arm_clarke_f32(float32_t Ia, float32_t Ib,
    float32_t *pIalpha, float32_t *pIbeta);

void arm_clarke_q31(q31_t Ia, q31_t Ib,
    q31_t *pIalpha, q31_t *pIbeta);
```

#### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `Ia` | in | `float32_t` / `q31_t` | A 相电流 |
| `Ib` | in | `float32_t` / `q31_t` | B 相电流 |
| `pIalpha` | out | `float32_t*` / `q31_t*` | α 轴分量 |
| `pIbeta` | out | `float32_t*` / `q31_t*` | β 轴分量 |

---

## 4. 逆 Clarke 变换

将两相静止坐标系 (Iα, Iβ) 变换回三相坐标系 (Ia, Ib)。

**公式**：
```
Ia = Iα
Ib = -½·Iα + (√3/2)·Iβ
```

### arm_inv_clarke_f32 / arm_inv_clarke_q31

#### 原型

```c
void arm_inv_clarke_f32(float32_t Ialpha, float32_t Ibeta,
    float32_t *pIa, float32_t *pIb);

void arm_inv_clarke_q31(q31_t Ialpha, q31_t Ibeta,
    q31_t *pIa, q31_t *pIb);
```

---

## 5. Park 变换

将两相静止坐标系 (Iα, Iβ) 变换到两相旋转坐标系 (Id, Iq)，实现解耦控制。

**公式**：
```
Id  = Iα·cosθ + Iβ·sinθ
Iq  = -Iα·sinθ + Iβ·cosθ
```

### arm_park_f32 / arm_park_q31

#### 原型

```c
void arm_park_f32(float32_t Ialpha, float32_t Ibeta,
    float32_t *pId, float32_t *pIq,
    float32_t sinVal, float32_t cosVal);

void arm_park_q31(q31_t Ialpha, q31_t Ibeta,
    q31_t *pId, q31_t *pIq,
    q31_t sinVal, q31_t cosVal);
```

#### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `Ialpha` | in | `float32_t` / `q31_t` | α 轴分量 |
| `Ibeta` | in | `float32_t` / `q31_t` | β 轴分量 |
| `pId` | out | `float32_t*` / `q31_t*` | d 轴分量（励磁电流） |
| `pIq` | out | `float32_t*` / `q31_t*` | q 轴分量（转矩电流） |
| `sinVal` | in | `float32_t` / `q31_t` | sin(θ)，转子位置角正弦 |
| `cosVal` | in | `float32_t` / `q31_t` | cos(θ)，转子位置角余弦 |

#### 说明

- `sinVal` 和 `cosVal` 需外部传入——典型做法是用 `arm_sin_cos_f32` 生成。
- 用于 FOC 中实现电流环解耦控制。

---

## 6. 逆 Park 变换

将两相旋转坐标系 (Id, Iq) 变换回两相静止坐标系 (Iα, Iβ)。

**公式**：
```
Iα = Id·cosθ - Iq·sinθ
Iβ = Id·sinθ + Iq·cosθ
```

### arm_inv_park_f32 / arm_inv_park_q31

#### 原型

```c
void arm_inv_park_f32(float32_t Id, float32_t Iq,
    float32_t *pIalpha, float32_t *pIbeta,
    float32_t sinVal, float32_t cosVal);

void arm_inv_park_q31(q31_t Id, q31_t Iq,
    q31_t *pIalpha, q31_t *pIbeta,
    q31_t sinVal, q31_t cosVal);
```

---

## 综合示例：FOC 电流采样处理流水线

```c
#include "arm_math.h"

// 假设已通过 ADC 读取到 U/V 相电流
float32_t Iu = adc_read(ADC_CH_U);
float32_t Iv = adc_read(ADC_CH_V);
// Iw = -Iu - Iv（不直接采样）

// 转子电角度（来自编码器/霍尔传感器），单位：度
float32_t theta_deg = get_rotor_angle_deg();

// 1. Clarke 变换：三相 → 两相静止
float32_t Ialpha, Ibeta;
arm_clarke_f32(Iu, Iv, &Ialpha, &Ibeta);

// 2. 生成 sin/cos
float32_t sinVal, cosVal;
arm_sin_cos_f32(theta_deg, &sinVal, &cosVal);

// 3. Park 变换：静止 → 旋转
float32_t Id, Iq;
arm_park_f32(Ialpha, Ibeta, &Id, &Iq, sinVal, cosVal);

// 4. 此时 Id/Iq 为解耦后的值，可分别做 PI 控制
// float32_t Vd = arm_pid_f32(&pid_id, Id_ref - Id);
// float32_t Vq = arm_pid_f32(&pid_iq, Iq_ref - Iq);

// 5. 逆 Park 变换（SVPWM 调制前）
float32_t Valpha, Vbeta;
arm_inv_park_f32(Vd, Vq, &Valpha, &Vbeta, sinVal, cosVal);

// 6. Valpha/Vbeta 送入 SVPWM 模块生成三相占空比
```

---

## 函数速查表

| 分类 | 核心函数 | 变体 | 说明 |
|------|---------|------|------|
| **PID** | `arm_pid_f32` | q31 / q15 | 位置式 PID 控制器 |
| **PID Init** | `arm_pid_init_f32` | q31 / q15 | 预计算 A0/A1/A2，可选清零状态 |
| **PID Reset** | `arm_pid_reset_f32` | q31 / q15 | 仅清零状态数组 |
| **Sin/Cos** | `arm_sin_cos_f32` | q31 | 同时计算正余弦，输入单位为**度** |
| **Clarke** | `arm_clarke_f32` | q31 | 三相 → 两相静止 |
| **Inv Clarke** | `arm_inv_clarke_f32` | q31 | 两相静止 → 三相 |
| **Park** | `arm_park_f32` | q31 | 两相静止 → 两相旋转 |
| **Inv Park** | `arm_inv_park_f32` | q31 | 两相旋转 → 两相静止 |
