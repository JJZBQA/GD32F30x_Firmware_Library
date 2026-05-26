# 快速数学函数 (Fast Math Functions)

**分类编号**: `02_FastMath.md`  
**函数数量**: 8  
**头文件**: `arm_math.h`  
**链接库**: `arm_cortexM4lf_math.lib`

---

## 概述

Fast Math 类别提供三角函数的快速逼近和平方根运算。与标准数学库 (`math.h`) 不同，CMSIS-DSP 的实现使用**查表 + 线性插值**算法，在保证足够精度的前提下大幅提升计算速度，适合实时 DSP 和控制应用。

本类别包含 3 个子功能组：

| 子功能 | 函数数 | 说明 |
|--------|--------|------|
| 正弦 (Sin) | 3 | `arm_sin_f32`, `arm_sin_q31`, `arm_sin_q15` |
| 余弦 (Cos) | 3 | `arm_cos_f32`, `arm_cos_q31`, `arm_cos_q15` |
| 平方根 (Sqrt) | 6 | 标量: `arm_sqrt_f32/q31/q15` + 向量: `arm_vsqrt_f32/q31/q15` |

> **注**: Cortex-M4F 带硬件 FPU，推荐优先使用 `f32` 变体而非定点数变体。

---

## arm_sin_f32 — 快速正弦近似（浮点）

使用查表 + 线性插值快速计算正弦值，精度约 ±1e-7，速度远快于 `math.h` 的 `sinf()`。

### 原型

```c
float32_t arm_sin_f32(float32_t x);
```

### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `x` | in | `float32_t` | 输入角度，单位**弧度** |

### 返回值

| 条件 | 返回值 |
|------|--------|
| 任意输入 | `sin(x)`，范围 `[-1.0, +1.0]` |

### 实现原理

- 使用 512 项正弦查找表 + 线性插值
- 将输入 `x` 映射到 `[0, 2π)` 区间，查表得到相邻两个采样点，线性插值得到结果
- 相比 `sinf()` 的泰勒展开 + 浮点运算，速度快约 **10~20 倍**

### 示例代码

```c
#include "arm_math.h"

void sin_f32_demo(void)
{
    float32_t val;

    val = arm_sin_f32(0.0f);      // sin(0)=0
    val = arm_sin_f32(1.5708f);   // sin(π/2) ≈ 1.0
    val = arm_sin_f32(3.14159f);  // sin(π) ≈ 0.0
    val = arm_sin_f32(6.28318f);  // sin(2π) ≈ 0.0

    // 生成 10 个采样点的正弦波
    float32_t wave[10];
    for (int i = 0; i < 10; i++)
    {
        wave[i] = arm_sin_f32(2.0f * 3.14159f * i / 10.0f);
        // wave[0]=0, wave[1]≈0.588, ...
    }
}
```

### 注意事项

1. **输入单位为弧度**，不是角度。需用 `degree * PI / 180` 转换。
2. **精度**: 典型误差约 1e-7，对于音频/控制应用完全足够；若需要双精度精度，应使用 `math.h` 的 `sin()`。
3. **输入范围无限制**: 函数内部自动将任意输入折回 `[0, 2π)`，不会溢出。
4. 在 Cortex-M4F 上，`arm_sin_f32` 仅需约 **64 个指令周期**（实测 120MHz），而 `sinf()` 约 200-400 周期。

---

## arm_sin_q31 — 快速正弦近似（Q31 定点）

使用查表 + 线性插值计算 Q31 格式的正弦值。

### 原型

```c
q31_t arm_sin_q31(q31_t x);
```

### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `x` | in | `q31_t` | 以 Q31 格式表示的**缩放弧度**，`2π` 对应 `0xFFFFFFFF` |

### 返回值

| 条件 | 返回值 |
|------|--------|
| 任意输入 | `sin(x)` 的 Q31 定点结果，范围 `[0x80000000, 0x7FFFFFFF]`（对应浮点 `[-1, +1)`） |

### Q31 弧度编码说明

Q31 定点数的最大范围 `[0, 0xFFFFFFFF]` 映射到弧度 `[0, 2π)`：

| 浮点弧度 | Q31 编码 |
|----------|---------|
| `0` | `0x00000000` |
| `π/2` | `0x40000000` |
| `π` | `0x80000000` |
| `3π/2` | `0xC0000000` |
| `2π` | `0xFFFFFFFF`（等效 0） |

### 示例代码

```c
#include "arm_math.h"

void sin_q31_demo(void)
{
    // sin(π/2) = 1.0 → Q31 格式
    q31_t val = arm_sin_q31(0x40000000);  // π/2
    // val ≈ 0x7FFFFFFF (对应浮点 +1.0)

    // 将浮点弧度转换为 Q31 弧度
    float32_t rad = 1.5708f;  // π/2
    q31_t q31_rad = (q31_t)(rad * 2147483648.0f / 6.283185307f);
    // 或使用宏: #define RAD_TO_Q31(r) ((q31_t)((r) * 341887755.0f))
    // 341887755 ≈ 2^31 / (2π)
}
```

### 注意事项

1. **Q31 弧度缩放**: `2π` 弧度映射到完整的 Q31 范围 `[0, 0xFFFFFFFF]`，而非 `[0, 2^31)`。这意味着溢出折回自动利用 32 位无符号回绕特性。
2. **精度**: 约 1 LSB 误差。
3. 适用于**定点 DSP 系统**（如无 FPU 的 Cortex-M3/M0）。在 Cortex-M4F 上应优先使用 `arm_sin_f32`。

---

## arm_sin_q15 — 快速正弦近似（Q15 定点）

使用查表 + 线性插值计算 Q15 格式的正弦值。

### 原型

```c
q15_t arm_sin_q15(q15_t x);
```

### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `x` | in | `q15_t` | 以 Q15 格式表示的**缩放弧度**，`2π` 对应 `0xFFFF` |

### 返回值

| 条件 | 返回值 |
|------|--------|
| 任意输入 | `sin(x)` 的 Q15 定点结果，范围 `[0x8000, 0x7FFF]`（对应浮点 `[-1, +1)`） |

### 示例代码

```c
#include "arm_math.h"

void sin_q15_demo(void)
{
    // sin(π/2) = 1.0 → Q15 格式
    q15_t val = arm_sin_q15(0x4000);  // π/2
    // val ≈ 0x7FFF (对应浮点 +1.0)

    // 浮点 → Q15 弧度
    float32_t rad = 3.14159f;  // π
    q15_t q15_rad = (q15_t)(rad * 32768.0f / 6.283185307f);
}
```

### 注意事项

1. 同 `arm_sin_q31` 的弧度缩放规则，只不过使用 16 位精度。
2. Q15 精度较低（15 位小数），适合对精度要求不高的场景。
3. 在音频处理中，Q15 常用于混音和音效处理。

---

## arm_cos_f32 — 快速余弦近似（浮点）

使用查表 + 线性插值快速计算余弦值。

### 原型

```c
float32_t arm_cos_f32(float32_t x);
```

### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `x` | in | `float32_t` | 输入角度，单位**弧度** |

### 返回值

| 条件 | 返回值 |
|------|--------|
| 任意输入 | `cos(x)`，范围 `[-1.0, +1.0]` |

### 示例代码

```c
#include "arm_math.h"

void cos_f32_demo(void)
{
    float32_t val;

    val = arm_cos_f32(0.0f);      // cos(0)=1.0
    val = arm_cos_f32(1.5708f);   // cos(π/2) ≈ 0.0
    val = arm_cos_f32(3.14159f);  // cos(π) ≈ -1.0

    // 与正弦配合生成正交信号
    float32_t sin_val, cos_val;
    float32_t theta = 0.785398f;  // π/4
    sin_val = arm_sin_f32(theta); // ≈ 0.707
    cos_val = arm_cos_f32(theta); // ≈ 0.707
}
```

### 注意事项

1. 内部实现与 `arm_sin_f32` 相同，仅查表相位偏移 π/2。
2. 速度和精度指标与 `arm_sin_f32` 一致。

---

## arm_cos_q31 — 快速余弦近似（Q31 定点）

### 原型

```c
q31_t arm_cos_q31(q31_t x);
```

### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `x` | in | `q31_t` | 以 Q31 格式表示的缩放弧度，`2π` 对应 `0xFFFFFFFF` |

### 返回值

| 条件 | 返回值 |
|------|--------|
| 任意输入 | `cos(x)` 的 Q31 定点结果，范围 `[0x80000000, 0x7FFFFFFF]` |

### 示例代码

```c
#include "arm_math.h"

void cos_q31_demo(void)
{
    q31_t val;

    val = arm_cos_q31(0x00000000);  // cos(0) = +1 → Q31: 0x7FFFFFFF
    val = arm_cos_q31(0x80000000);  // cos(π) = -1 → Q31: 0x80000000
}
```

---

## arm_cos_q15 — 快速余弦近似（Q15 定点）

### 原型

```c
q15_t arm_cos_q15(q15_t x);
```

### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `x` | in | `q15_t` | 以 Q15 格式表示的缩放弧度，`2π` 对应 `0xFFFF` |

### 返回值

| 条件 | 返回值 |
|------|--------|
| 任意输入 | `cos(x)` 的 Q15 定点结果，范围 `[0x8000, 0x7FFF]` |

### 示例代码

```c
#include "arm_math.h"

void cos_q15_demo(void)
{
    q15_t val;

    val = arm_cos_q15(0x4000);  // cos(π/2) ≈ 0 → Q15: 0x0000
    val = arm_cos_q15(0x0000);  // cos(0)  = 1 → Q15: 0x7FFF
}
```

---

## arm_sqrt_f32 — 浮点平方根

计算浮点数的平方根。在 Cortex-M4F 上直接映射为硬件 `VSQRT` 指令，速度极快。

### 原型

```c
arm_status arm_sqrt_f32(float32_t in, float32_t *pOut);
```

### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `in` | in | `float32_t` | 输入值，必须 ≥ 0 |
| `pOut` | out | `float32_t*` | 指向输出缓冲区的指针，存储 `√in` |

### 返回值

| 返回值 | 含义 |
|--------|------|
| `ARM_MATH_SUCCESS` (0) | 计算成功，`pOut` 中为有效结果 |
| `ARM_MATH_ARGUMENT_ERROR` (-1) | 输入为负数，`*pOut = 0.0f` |

### 示例代码

```c
#include "arm_math.h"

void sqrt_f32_demo(void)
{
    float32_t val;
    arm_status status;

    // 正常情况
    status = arm_sqrt_f32(25.0f, &val);
    // status = ARM_MATH_SUCCESS, val ≈ 5.0f

    // 零
    status = arm_sqrt_f32(0.0f, &val);
    // val = 0.0f

    // 负数 — 返回错误
    status = arm_sqrt_f32(-9.0f, &val);
    // status = ARM_MATH_ARGUMENT_ERROR, val = 0.0f

    // 向量求模长
    float32_t x = 3.0f, y = 4.0f;
    float32_t mag;
    arm_sqrt_f32(x * x + y * y, &mag);
    // mag ≈ 5.0f
}
```

### 注意事项

1. **硬件加速**: 在 `__CC_ARM` + `__TARGET_FPU_VFP` 或 `__ICCARM__` + `__ARMVFP__` 条件下，直接内联 `VSQRT` 指令；否则回退到 `sqrtf()`。
2. 该函数为 `__STATIC_FORCEINLINE`，始终内联展开，无函数调用开销。
3. 输入为负数时不会产生硬件异常，而是返回错误码并将输出置零。

---

## arm_sqrt_q31 — Q31 定点平方根

使用牛顿-拉夫森（Newton-Raphson）迭代法计算 Q31 格式的平方根。

### 原型

```c
arm_status arm_sqrt_q31(q31_t in, q31_t *pOut);
```

### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `in` | in | `q31_t` | 输入值，范围 `[0, 0x7FFFFFFF]`，对应浮点 `[0, 1)` |
| `pOut` | out | `q31_t*` | 指向输出缓冲区的指针，存储 `√in`（Q31 格式） |

### 返回值

| 返回值 | 含义 |
|--------|------|
| `ARM_MATH_SUCCESS` (0) | 计算成功 |
| `ARM_MATH_ARGUMENT_ERROR` (-1) | 输入为负，`*pOut = 0` |

### 示例代码

```c
#include "arm_math.h"

void sqrt_q31_demo(void)
{
    q31_t val;
    arm_status status;

    // √(0.25) → 0.5
    // 0.25f in Q31 = 0x20000000
    status = arm_sqrt_q31(0x20000000, &val);
    // val ≈ 0x40000000 (对应浮点 0.5)

    // √(0.0) = 0
    status = arm_sqrt_q31(0x00000000, &val);
    // val = 0x00000000

    // 负数输入 — 返回错误
    status = arm_sqrt_q31(0x80000000, &val);
    // status = ARM_MATH_ARGUMENT_ERROR
}
```

### 注意事项

1. **输入上限**: Q31 最大值 `0x7FFFFFFF` 对应浮点 `0.9999999995`，因此 `√(0x7FFFFFFF) ≈ 0x7FFFFFFF`。
2. **迭代算法**: 初始猜测 `x0 = in/2`，然后迭代 `x1 = 1/2 * (x0 + in/x0)` 直到收敛。通常 5-6 次迭代即可达到 Q31 精度。
3. 定点数平方根在无 FPU 的 MCU 上非常有用，但在 GD32F303（有 FPU）上推荐使用 `arm_sqrt_f32`。

---

## arm_sqrt_q15 — Q15 定点平方根

### 原型

```c
arm_status arm_sqrt_q15(q15_t in, q15_t *pOut);
```

### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `in` | in | `q15_t` | 输入值，范围 `[0, 0x7FFF]`，对应浮点 `[0, 1)` |
| `pOut` | out | `q15_t*` | 指向输出缓冲区的指针，存储 `√in`（Q15 格式） |

### 返回值

| 返回值 | 含义 |
|--------|------|
| `ARM_MATH_SUCCESS` (0) | 计算成功 |
| `ARM_MATH_ARGUMENT_ERROR` (-1) | 输入为负，`*pOut = 0` |

### 示例代码

```c
#include "arm_math.h"

void sqrt_q15_demo(void)
{
    q15_t val;
    arm_status status;

    // √(0.25) → 0.5
    // 0.25f in Q15 = 0x2000
    status = arm_sqrt_q15(0x2000, &val);
    // val ≈ 0x4000 (对应浮点 0.5)

    // √(1.0) — Q15 最大有效输入
    status = arm_sqrt_q15(0x7FFF, &val);
    // val ≈ 0x7FFF
}
```

### 注意事项

1. 同 `arm_sqrt_q31` 的牛顿-拉夫森算法，但使用 16 位运算，速度更快但精度较低。
2. Q15 的精度约为 15 位，适合音频级别应用。

---

## arm_vsqrt_f32 — 向量浮点平方根

批量计算浮点数组中每个元素的平方根。

### 原型

```c
void arm_vsqrt_f32(float32_t *pIn, float32_t *pOut, uint16_t len);
```

### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pIn` | in | `float32_t*` | 输入向量（每个元素必须 ≥ 0） |
| `pOut` | out | `float32_t*` | 输出向量，存储每个输入元素的平方根 |
| `len` | in | `uint16_t` | 向量长度 |

### 返回值

无返回值。输入中的负数元素对应输出为 `0.0f`。

### 示例代码

```c
#include "arm_math.h"

void vsqrt_f32_demo(void)
{
    float32_t in[8]  = {0.0f, 1.0f, 4.0f, 9.0f, 16.0f, 25.0f, 36.0f, 49.0f};
    float32_t out[8];

    arm_vsqrt_f32(in, out, 8);
    // out = {0.0, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0}

    // 计算 2D 向量模长（批量）
    float32_t x[4] = {3.0f, 0.0f, -3.0f, 5.0f};
    float32_t y[4] = {4.0f, 1.0f, -4.0f, 12.0f};
    float32_t mag[4];
    float32_t sq[4];
    for (int i = 0; i < 4; i++)
        sq[i] = x[i] * x[i] + y[i] * y[i];
    arm_vsqrt_f32(sq, mag, 4);
    // mag = {5.0, 1.0, 5.0, 13.0}
}
```

### 注意事项

1. 向量版本内部循环调用 `arm_sqrt_f32` 逐元素计算。
2. 对于大量数据的平方根运算，使用向量版本可以减少循环开销。
3. 负元素不会中断处理，但其输出为 0。

---

## arm_vsqrt_q31 — 向量 Q31 平方根

### 原型

```c
void arm_vsqrt_q31(q31_t *pIn, q31_t *pOut, uint16_t len);
```

### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pIn` | in | `q31_t*` | 输入向量，范围 `[0, 0x7FFFFFFF]` |
| `pOut` | out | `q31_t*` | 输出向量 |
| `len` | in | `uint16_t` | 向量长度 |

### 返回值

无返回值。

### 示例代码

```c
#include "arm_math.h"

void vsqrt_q31_demo(void)
{
    // 对应浮点 [0.0, 0.25, 0.5, 1.0)
    q31_t in[4]  = {0x00000000, 0x20000000, 0x40000000, 0x7FFFFFFF};
    q31_t out[4];

    arm_vsqrt_q31(in, out, 4);
    // out[0] = 0x00000000  (√0)
    // out[1] ≈ 0x2D413CCC  (√0.25 ≈ 0.5)
    // out[2] ≈ 0x40000000  (√0.5 ≈ 0.7071)
    // out[3] ≈ 0x7FFFFFFF  (√1.0)
}
```

---

## arm_vsqrt_q15 — 向量 Q15 平方根

### 原型

```c
void arm_vsqrt_q15(q15_t *pIn, q15_t *pOut, uint16_t len);
```

### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pIn` | in | `q15_t*` | 输入向量，范围 `[0, 0x7FFF]` |
| `pOut` | out | `q15_t*` | 输出向量 |
| `len` | in | `uint16_t` | 向量长度 |

### 返回值

无返回值。

### 示例代码

```c
#include "arm_math.h"

void vsqrt_q15_demo(void)
{
    q15_t in[4]  = {0x0000, 0x2000, 0x4000, 0x7FFF};
    q15_t out[4];

    arm_vsqrt_q15(in, out, 4);
    // out[0] = 0x0000  (√0)
    // out[1] ≈ 0x2D41  (√0.25 ≈ 0.5)
    // out[2] ≈ 0x5A82  (√0.5 ≈ 0.7071)
    // out[3] ≈ 0x7FFF  (√1.0)
}
```

---

## 性能参考

以下为 GD32F303CBT6 @ 120MHz 实测周期数：

| 函数 | 周期数 | 说明 |
|------|--------|------|
| `arm_sin_f32` | 64 | 查表+插值，含弧度折回 |
| `arm_cos_f32` | 64 | 同 sin |
| `arm_sqrt_f32` | 1-4 | 映射为硬件 VSQRT 指令 |
| `arm_sqrt_q31` | ~60 | 牛顿迭代法 |
| `arm_sqrt_q15` | ~30 | 牛顿迭代法（16位） |
| `arm_vsqrt_f32` | 1-4/元素 | 批量调用，逐元素 VSQRT |

## 选择指南

| 应用场景 | 推荐函数 | 原因 |
|----------|---------|------|
| 角度→正弦/余弦（控制环路） | `arm_sin_f32` / `arm_cos_f32` | 快速、精度够用 |
| 精确数学计算（仿真、验证） | `math.h` 的 `sinf()` / `cosf()` | 双精度更高 |
| 无 FPU 的 MCU（Cortex-M0/M3） | `arm_sin_q31` / `arm_cos_q31` | 定点数专用 |
| 求模长、距离 | `arm_sqrt_f32` | 单值最快 |
| 批量归一化、RMS 计算 | `arm_vsqrt_f32` | 减少循环开销 |
| 音频增益、RMS 电平 | `arm_sqrt_q15` / `arm_vsqrt_q15` | 16 位足够 |

---

*文档版本: v1.0 — 对应 CMSIS-DSP V1.6.0*
