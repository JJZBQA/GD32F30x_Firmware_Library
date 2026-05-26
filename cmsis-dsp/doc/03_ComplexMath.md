# 复数数学函数 (Complex Math Functions)

**CMSIS-DSP V1.6.0** — 6 组函数，覆盖 f32 / q31 / q15 三种数据类型

---

## 复数数据存储格式

CMSIS-DSP 中的所有复数均采用 **交错存储格式 (Interleaved Format)**，即实部和虚部在数组中交替排列：

```
索引:  0     1     2     3     4     5    ...   2N-2   2N-1
数据:  Re0   Im0   Re1   Im1   Re2   Im2  ...   ReN-1  ImN-1
```

因此，一个包含 **N 个复数** 的数组，物理长度为 **2N 个元素**。`numSamples` 参数总是表示 **复数的个数**（而非数组元素总数）。

> **示例**: 复数 `{1+2j, 3+4j, 5+6j}` 在内存中的排列为：
> `[1.0f, 2.0f, 3.0f, 4.0f, 5.0f, 6.0f]`

---

## 1. arm_cmplx_conj — 复数共轭

计算每个复数的共轭：`conj(a+bj) = a - bj`

```
pDst[2*i]     = pSrc[2*i]
pDst[2*i+1]   = -pSrc[2*i+1]
```

### 原型

```c
void arm_cmplx_conj_f32(
    const float32_t *pSrc,
    float32_t *pDst,
    uint32_t numSamples);

void arm_cmplx_conj_q31(
    const q31_t *pSrc,
    q31_t *pDst,
    uint32_t numSamples);

void arm_cmplx_conj_q15(
    const q15_t *pSrc,
    q15_t *pDst,
    uint32_t numSamples);
```

### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrc` | 输入 | `const float32_t*` / `q31_t*` / `q15_t*` | 输入复数数组，长度为 `2 * numSamples` |
| `pDst` | 输出 | `float32_t*` / `q31_t*` / `q15_t*` | 输出复数数组，长度为 `2 * numSamples` |
| `numSamples` | 输入 | `uint32_t` | 待处理的复数个数 |

### 返回值

无（`void`）

### 示例代码

```c
#include "arm_math.h"

void demo_cmplx_conj(void)
{
    float32_t input[6] = {1.0f, 2.0f, 3.0f, 4.0f, 5.0f, 6.0f};
    float32_t output[6];

    arm_cmplx_conj_f32(input, output, 3);

    // output = [1, -2, 3, -4, 5, -6]
    // 即复数: 1-2j, 3-4j, 5-6j
}
```

### 注意事项

- 允许 **原地运算**（`pDst = pSrc`），此时输入数据被直接修改
- Q31 和 Q15 定点变体内部使用饱和运算，防止溢出

---

## 2. arm_cmplx_mag — 复数模值

计算每个复数的模（幅度）：`|a+bj| = sqrt(a² + b²)`

```
pDst[i] = sqrt(pSrc[2*i]² + pSrc[2*i+1]²)
```

输入为复数数组（2N 个元素），输出为实数数组（N 个元素）。

### 原型

```c
void arm_cmplx_mag_f32(
    const float32_t *pSrc,
    float32_t *pDst,
    uint32_t numSamples);

void arm_cmplx_mag_q31(
    const q31_t *pSrc,
    q31_t *pDst,
    uint32_t numSamples);

void arm_cmplx_mag_q15(
    const q15_t *pSrc,
    q15_t *pDst,
    uint32_t numSamples);
```

### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrc` | 输入 | `const float32_t*` / `q31_t*` / `q15_t*` | 输入复数数组，长度为 `2 * numSamples` |
| `pDst` | 输出 | `float32_t*` / `q31_t*` / `q15_t*` | 输出实数数组，长度为 `numSamples` |
| `numSamples` | 输入 | `uint32_t` | 待处理的复数个数 |

### 返回值

无（`void`）

### 示例代码

```c
#include "arm_math.h"
#include <stdio.h>

void demo_cmplx_mag(void)
{
    float32_t input[4] = {3.0f, 4.0f, 0.0f, 1.0f, 8.0f, 6.0f, 1.0f, 1.0f};
    float32_t mag[4];
    uint32_t i;

    arm_cmplx_mag_f32(input, mag, 4);

    // mag[0] = sqrt(3² + 4²) = 5.0
    // mag[1] = sqrt(0² + 1²) = 1.0
    // mag[2] = sqrt(8² + 6²) = 10.0
    // mag[3] = sqrt(1² + 1²) = 1.414...

    for (i = 0; i < 4; i++) {
        printf("mag[%u] = %f\n", i, mag[i]);
    }
}
```

### 注意事项

- `f32` 变体内部调用 `sqrtf()`，使用硬件 FPU 加速
- Q31 变体使用查表 + 牛顿迭代法逼近平方根
- Q15 变体内部采用 64 位累加以避免中间溢出

---

## 3. arm_cmplx_mag_squared — 复数模平方

计算每个复数的模平方：`|a+bj|² = a² + b²`

```
pDst[i] = pSrc[2*i]² + pSrc[2*i+1]²
```

相比 `arm_cmplx_mag`，省去了 `sqrt()` 运算，速度更快。当只需要比较幅值大小或将幅值用于后续平方运算时，应优先使用本函数。

### 原型

```c
void arm_cmplx_mag_squared_f32(
    const float32_t *pSrc,
    float32_t *pDst,
    uint32_t numSamples);

void arm_cmplx_mag_squared_q31(
    const q31_t *pSrc,
    q31_t *pDst,
    uint32_t numSamples);

void arm_cmplx_mag_squared_q15(
    const q15_t *pSrc,
    q15_t *pDst,
    uint32_t numSamples);
```

### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrc` | 输入 | `const float32_t*` / `q31_t*` / `q15_t*` | 输入复数数组，长度为 `2 * numSamples` |
| `pDst` | 输出 | `float32_t*` / `q31_t*` / `q15_t*` | 输出实数数组，长度为 `numSamples` |
| `numSamples` | 输入 | `uint32_t` | 待处理的复数个数 |

### 返回值

无（`void`）

### 示例代码

```c
#include "arm_math.h"

void demo_cmplx_mag_squared(void)
{
    float32_t input[4] = {3.0f, 4.0f, 1.0f, 1.0f, 0.0f, 0.0f, -1.0f, -1.0f};
    float32_t magSq[4];

    arm_cmplx_mag_squared_f32(input, magSq, 4);

    // magSq[0] = 3² + 4² = 25.0
    // magSq[1] = 1² + 1² = 2.0
    // magSq[2] = 0² + 0² = 0.0
    // magSq[3] = (-1)² + (-1)² = 2.0
}
```

### 注意事项

- 如果后续需要 `sqrt()`，请直接使用 `arm_cmplx_mag`；如果只用幅值做比较或能量计算，使用本函数更高效
- Q31 变体使用 1.31 格式，平方后绝对值可能超过 1.0，内部采用 `q63_t` 中间累加后右移饱和，结果仍以 Q31 返回

---

## 4. arm_cmplx_dot_prod — 复数点积

计算两个复数向量的点积。两个复数向量 `A` 和 `B` 的点积定义为：

```
realResult = Σ( Re(A[i])·Re(B[i]) - Im(A[i])·Im(B[i]) )
imagResult = Σ( Re(A[i])·Im(B[i]) + Im(A[i])·Re(B[i]) )
```

分别通过输出参数返回结果的实部和虚部。

### 原型

```c
void arm_cmplx_dot_prod_f32(
    const float32_t *pSrcA,
    const float32_t *pSrcB,
    uint32_t numSamples,
    float32_t *realResult,
    float32_t *imagResult);

void arm_cmplx_dot_prod_q31(
    const q31_t *pSrcA,
    const q31_t *pSrcB,
    uint32_t numSamples,
    q63_t *realResult,
    q63_t *imagResult);

void arm_cmplx_dot_prod_q15(
    const q15_t *pSrcA,
    const q15_t *pSrcB,
    uint32_t numSamples,
    q31_t *realResult,
    q31_t *imagResult);
```

### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrcA` | 输入 | `const float32_t*` / `q31_t*` / `q15_t*` | 输入复数向量 A，长度 `2 * numSamples` |
| `pSrcB` | 输入 | `const float32_t*` / `q31_t*` / `q15_t*` | 输入复数向量 B，长度 `2 * numSamples` |
| `numSamples` | 输入 | `uint32_t` | 复数个数 |
| `realResult` | 输出 | `float32_t*` / `q63_t*` / `q31_t*` | 点积结果的实部 |
| `imagResult` | 输出 | `float32_t*` / `q63_t*` / `q31_t*` | 点积结果的虚部 |

### 返回值

无（`void`）

### 示例代码

```c
#include "arm_math.h"
#include <stdio.h>

void demo_cmplx_dot_prod(void)
{
    float32_t vecA[4] = {1.0f, 2.0f, 3.0f, 4.0f};  // A = [1+2j, 3+4j]
    float32_t vecB[4] = {5.0f, 6.0f, 7.0f, 8.0f};  // B = [5+6j, 7+8j]
    float32_t real, imag;

    arm_cmplx_dot_prod_f32(vecA, vecB, 2, &real, &imag);

    // real = (1·5 - 2·6) + (3·7 - 4·8) = (5-12) + (21-32) = -7 - 11 = -18
    // imag = (1·6 + 2·5) + (3·8 + 4·7) = (6+10) + (24+28) = 16 + 52 = 68
    // 结果: -18 + 68j

    printf("dot = %f + %fj\n", real, imag);
}
```

### 注意事项

- `f32` 变体的结果通过 `float32_t*` 指针返回；`q31` 变体使用 `q63_t*`（2.62 格式）以避免 32 位累加溢出；`q15` 变体使用 `q31_t*`（2.30 格式）
- 不允许原地运算（`pSrcA`/`pSrcB` 与 `realResult`/`imagResult` 不可重叠）

---

## 5. arm_cmplx_mult_real — 复数 × 实数

将每个复数乘以一个实数标量：

```
pCmplxDst[2*i]     = pSrcCmplx[2*i]   * pSrcReal[i]
pCmplxDst[2*i+1]   = pSrcCmplx[2*i+1] * pSrcReal[i]
```

### 原型

```c
void arm_cmplx_mult_real_f32(
    const float32_t *pSrcCmplx,
    const float32_t *pSrcReal,
    float32_t *pCmplxDst,
    uint32_t numSamples);

void arm_cmplx_mult_real_q31(
    const q31_t *pSrcCmplx,
    const q31_t *pSrcReal,
    q31_t *pCmplxDst,
    uint32_t numSamples);

void arm_cmplx_mult_real_q15(
    const q15_t *pSrcCmplx,
    const q15_t *pSrcReal,
    q15_t *pCmplxDst,
    uint32_t numSamples);
```

### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrcCmplx` | 输入 | `const float32_t*` / `q31_t*` / `q15_t*` | 输入复数向量，长度 `2 * numSamples` |
| `pSrcReal` | 输入 | `const float32_t*` / `q31_t*` / `q15_t*` | 输入实数向量，长度 `numSamples` |
| `pCmplxDst` | 输出 | `float32_t*` / `q31_t*` / `q15_t*` | 输出复数向量，长度 `2 * numSamples` |
| `numSamples` | 输入 | `uint32_t` | 元素个数 |

### 返回值

无（`void`）

### 示例代码

```c
#include "arm_math.h"

void demo_cmplx_mult_real(void)
{
    float32_t cmplx[6] = {1.0f, 2.0f, 3.0f, 4.0f, 5.0f, 6.0f};
    float32_t real[3]  = {2.0f, 0.5f, -1.0f};
    float32_t dst[6];

    arm_cmplx_mult_real_f32(cmplx, real, dst, 3);

    // dst[0..1] = (1+2j) * 2.0   = 2+4j
    // dst[2..3] = (3+4j) * 0.5   = 1.5+2j
    // dst[4..5] = (5+6j) * (-1)  = -5-6j
}
```

### 注意事项

- 允许原地运算（`pCmplxDst = pSrcCmplx`）
- Q31/Q15 定点变体使用饱和乘法，结果自动缩放到原 Q 格式

---

## 6. arm_cmplx_mult_cmplx — 复数 × 复数

两个复数逐元素相乘：

```
pDst[2*i]     = pSrcA[2*i]*pSrcB[2*i] - pSrcA[2*i+1]*pSrcB[2*i+1]
pDst[2*i+1]   = pSrcA[2*i]*pSrcB[2*i+1] + pSrcA[2*i+1]*pSrcB[2*i]
```

即标准的复数乘法 `(a+bj)·(c+dj) = (ac-bd) + (ad+bc)j`。

### 原型

```c
void arm_cmplx_mult_cmplx_f32(
    const float32_t *pSrcA,
    const float32_t *pSrcB,
    float32_t *pDst,
    uint32_t numSamples);

void arm_cmplx_mult_cmplx_q31(
    const q31_t *pSrcA,
    const q31_t *pSrcB,
    q31_t *pDst,
    uint32_t numSamples);

void arm_cmplx_mult_cmplx_q15(
    const q15_t *pSrcA,
    const q15_t *pSrcB,
    q15_t *pDst,
    uint32_t numSamples);
```

### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrcA` | 输入 | `const float32_t*` / `q31_t*` / `q15_t*` | 输入复数向量 A，长度 `2 * numSamples` |
| `pSrcB` | 输入 | `const float32_t*` / `q31_t*` / `q15_t*` | 输入复数向量 B，长度 `2 * numSamples` |
| `pDst` | 输出 | `float32_t*` / `q31_t*` / `q15_t*` | 输出复数向量，长度 `2 * numSamples` |
| `numSamples` | 输入 | `uint32_t` | 复数个数 |

### 返回值

无（`void`）

### 示例代码

```c
#include "arm_math.h"
#include <stdio.h>

void demo_cmplx_mult_cmplx(void)
{
    float32_t vecA[4] = {1.0f, 2.0f, 3.0f, 4.0f};  // A = [1+2j, 3+4j]
    float32_t vecB[4] = {5.0f, 6.0f, 7.0f, 8.0f};  // B = [5+6j, 7+8j]
    float32_t dst[4];

    arm_cmplx_mult_cmplx_f32(vecA, vecB, dst, 2);

    // dst[0..1] = (1+2j)*(5+6j) = (5-12) + (6+10)j = -7 + 16j
    // dst[2..3] = (3+4j)*(7+8j) = (21-32) + (24+28)j = -11 + 52j

    printf("(%f+%fj) * (%f+%fj) = %f+%fj\n",
           vecA[0], vecA[1], vecB[0], vecB[1],
           dst[0], dst[1]);
}
```

### 注意事项

- 允许原地运算（`pDst = pSrcA` 或 `pDst = pSrcB`），但需确保输出缓冲区不重叠于另一个输入
- Q31 变体使用 1.31 格式，中间乘法用 `q63_t` 暂存，最后经饱和截位返回 Q31
- Q15 变体使用 1.15 格式，内部用 32 位暂存中间结果

---

## 函数速查表

| 函数 | 输入→输出 维度变化 | 关键公式 |
|------|-------------------|---------|
| `arm_cmplx_conj_*` | 复数(2N) → 复数(2N) | `(a+bj)* = a - bj` |
| `arm_cmplx_mag_*` | 复数(2N) → 实数(N) | `sqrt(a²+b²)` |
| `arm_cmplx_mag_squared_*` | 复数(2N) → 实数(N) | `a²+b²` |
| `arm_cmplx_dot_prod_*` | 复数(2N)×2 → 实数×2 | `Σ(A·conj(B))` 的实/虚部分别返回 |
| `arm_cmplx_mult_real_*` | 复数(2N) + 实数(N) → 复数(2N) | 实部虚部均乘以实数 |
| `arm_cmplx_mult_cmplx_*` | 复数(2N)×2 → 复数(2N) | `(a+bj)(c+dj) = (ac-bd)+(ad+bc)j` |

## 数据类型变体对照

| 后缀 | 类型 | 位宽 | 数值范围 | GD32F303 推荐 |
|------|------|------|---------|:------------:|
| `f32` | `float32_t` (`float`) | 32 位 | ±3.4×10³⁸ | **推荐** |
| `q31` | `q31_t` (`int32_t`) | 32 位 | [-1, +1) | 定点替代 |
| `q15` | `q15_t` (`int16_t`) | 16 位 | [-1, +1) | 定点替代 |
