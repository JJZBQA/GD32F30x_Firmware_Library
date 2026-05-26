# CMSIS-DSP 基础数学函数 (Basic Math Functions)

## 概述

基础数学函数是 CMSIS-DSP 库中最常用的运算单元，提供**逐元素**的向量运算。所有函数均以 `arm_` 为前缀，按数据类型分为 `f32`（单精度浮点）、`q31`（Q31 定点）、`q15`（Q15 定点）和 `q7`（Q7 定点）四个变体。

**GD32F303 (Cortex-M4F)** 带有 FPU，建议计算密集场景优先选用 `f32` 版本以获得硬件加速。定点数版本 (`q31`/`q15`/`q7`) 适用于无 FPU 或对存储/带宽有严格要求的场景。

---

## 1. arm_add — 向量加法

`pDst[n] = pSrcA[n] + pSrcB[n]`，对两个输入向量的对应元素做加法。

### 1.1 arm_add_f32

### 原型

```c
void arm_add_f32(
    const float32_t *pSrcA,
    const float32_t *pSrcB,
    float32_t *pDst,
    uint32_t blockSize);
```

### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrcA` | in | `const float32_t*` | 第一个输入向量指针 |
| `pSrcB` | in | `const float32_t*` | 第二个输入向量指针 |
| `pDst` | out | `float32_t*` | 输出向量指针 |
| `blockSize` | in | `uint32_t` | 向量长度 |

### 返回值

无

### 示例代码

```c
#include "arm_math.h"

float32_t a[4] = {1.0f, 2.0f, 3.0f, 4.0f};
float32_t b[4] = {0.5f, 1.5f, 2.5f, 3.5f};
float32_t dst[4];

arm_add_f32(a, b, dst, 4);
// dst = {1.5f, 3.5f, 5.5f, 7.5f}
```

### 注意事项

浮点加法无溢出风险，结果直接写入 `pDst`。允许 `pDst` 与 `pSrcA` 或 `pSrcB` 指向同一缓冲区（原地运算）。

---

### 1.2 arm_add_q31

### 原型

```c
void arm_add_q31(
    const q31_t *pSrcA,
    const q31_t *pSrcB,
    q31_t *pDst,
    uint32_t blockSize);
```

### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrcA` | in | `const q31_t*` | 第一个 Q31 输入向量 |
| `pSrcB` | in | `const q31_t*` | 第二个 Q31 输入向量 |
| `pDst` | out | `q31_t*` | 输出向量 |
| `blockSize` | in | `uint32_t` | 向量长度 |

### 示例代码

```c
q31_t a[4] = {0x10000000, 0x20000000, 0x30000000, 0x40000000};
q31_t b[4] = {0x08000000, 0x04000000, 0x02000000, 0x01000000};
q31_t dst[4];

arm_add_q31(a, b, dst, 4);
// dst[0] = 0x18000000  (0.1875 Q31)
```

### 注意事项

Q31 为 32 位定点数，值域 `[-1, 1)`。加法结果饱和到 `0x7FFFFFFF` 或 `0x80000000`，不会回绕。

---

### 1.3 arm_add_q15

### 原型

```c
void arm_add_q15(
    const q15_t *pSrcA,
    const q15_t *pSrcB,
    q15_t *pDst,
    uint32_t blockSize);
```

### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrcA` | in | `const q15_t*` | 第一个 Q15 输入向量 |
| `pSrcB` | in | `const q15_t*` | 第二个 Q15 输入向量 |
| `pDst` | out | `q15_t*` | 输出向量 |
| `blockSize` | in | `uint32_t` | 向量长度 |

### 示例代码

```c
q15_t a[4] = {0x1000, 0x2000, 0x3000, 0x4000};
q15_t b[4] = {0x0800, 0x0400, 0x0200, 0x0100};
q15_t dst[4];

arm_add_q15(a, b, dst, 4);
// dst[0] = 0x1800
```

### 注意事项

结果饱和到 16 位 Q15 范围 `[-32768, 32767]`。

---

### 1.4 arm_add_q7

### 原型

```c
void arm_add_q7(
    const q7_t *pSrcA,
    const q7_t *pSrcB,
    q7_t *pDst,
    uint32_t blockSize);
```

### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrcA` | in | `const q7_t*` | 第一个 Q7 输入向量 |
| `pSrcB` | in | `const q7_t*` | 第二个 Q7 输入向量 |
| `pDst` | out | `q7_t*` | 输出向量 |
| `blockSize` | in | `uint32_t` | 向量长度 |

### 示例代码

```c
q7_t a[4] = {0x10, 0x20, 0x30, 0x40};
q7_t b[4] = {0x08, 0x04, 0x02, 0x01};
q7_t dst[4];

arm_add_q7(a, b, dst, 4);
// dst[0] = 0x18
```

### 注意事项

结果饱和到 8 位 Q7 范围 `[-128, 127]`。

---

## 2. arm_sub — 向量减法

`pDst[n] = pSrcA[n] - pSrcB[n]`，对两个输入向量的对应元素做减法。

### 2.1 arm_sub_f32

### 原型

```c
void arm_sub_f32(
    const float32_t *pSrcA,
    const float32_t *pSrcB,
    float32_t *pDst,
    uint32_t blockSize);
```

### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrcA` | in | `const float32_t*` | 被减数向量 |
| `pSrcB` | in | `const float32_t*` | 减数向量 |
| `pDst` | out | `float32_t*` | 输出向量 |
| `blockSize` | in | `uint32_t` | 向量长度 |

### 示例代码

```c
#include "arm_math.h"

float32_t a[4] = {5.0f, 4.0f, 3.0f, 2.0f};
float32_t b[4] = {1.0f, 1.0f, 1.0f, 1.0f};
float32_t dst[4];

arm_sub_f32(a, b, dst, 4);
// dst = {4.0f, 3.0f, 2.0f, 1.0f}
```

### 注意事项

浮点减法无溢出风险，可原地运算。

---

### 2.2 arm_sub_q31

### 原型

```c
void arm_sub_q31(
    const q31_t *pSrcA,
    const q31_t *pSrcB,
    q31_t *pDst,
    uint32_t blockSize);
```

### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrcA` | in | `const q31_t*` | 被减数 Q31 向量 |
| `pSrcB` | in | `const q31_t*` | 减数 Q31 向量 |
| `pDst` | out | `q31_t*` | 输出向量 |
| `blockSize` | in | `uint32_t` | 向量长度 |

### 示例代码

```c
q31_t a[4] = {0x40000000, 0x30000000, 0x20000000, 0x10000000};
q31_t b[4] = {0x10000000, 0x10000000, 0x10000000, 0x10000000};
q31_t dst[4];

arm_sub_q31(a, b, dst, 4);
// dst[0] = 0x30000000
```

### 注意事项

减法结果饱和处理，不会回绕。

---

### 2.3 arm_sub_q15

### 原型

```c
void arm_sub_q15(
    const q15_t *pSrcA,
    const q15_t *pSrcB,
    q15_t *pDst,
    uint32_t blockSize);
```

### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrcA` | in | `const q15_t*` | 被减数 Q15 向量 |
| `pSrcB` | in | `const q15_t*` | 减数 Q15 向量 |
| `pDst` | out | `q15_t*` | 输出向量 |
| `blockSize` | in | `uint32_t` | 向量长度 |

### 示例代码

```c
q15_t a[4] = {0x5000, 0x4000, 0x3000, 0x2000};
q15_t b[4] = {0x1000, 0x1000, 0x1000, 0x1000};
q15_t dst[4];

arm_sub_q15(a, b, dst, 4);
// dst[0] = 0x4000
```

---

### 2.4 arm_sub_q7

### 原型

```c
void arm_sub_q7(
    const q7_t *pSrcA,
    const q7_t *pSrcB,
    q7_t *pDst,
    uint32_t blockSize);
```

### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrcA` | in | `const q7_t*` | 被减数 Q7 向量 |
| `pSrcB` | in | `const q7_t*` | 减数 Q7 向量 |
| `pDst` | out | `q7_t*` | 输出向量 |
| `blockSize` | in | `uint32_t` | 向量长度 |

### 示例代码

```c
q7_t a[4] = {0x50, 0x40, 0x30, 0x20};
q7_t b[4] = {0x10, 0x10, 0x10, 0x10};
q7_t dst[4];

arm_sub_q7(a, b, dst, 4);
// dst[0] = 0x40
```

---

## 3. arm_mult — 向量乘法

`pDst[n] = pSrcA[n] * pSrcB[n]`，逐元素相乘。

### 3.1 arm_mult_f32

### 原型

```c
void arm_mult_f32(
    const float32_t *pSrcA,
    const float32_t *pSrcB,
    float32_t *pDst,
    uint32_t blockSize);
```

### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrcA` | in | `const float32_t*` | 乘数向量 A |
| `pSrcB` | in | `const float32_t*` | 乘数向量 B |
| `pDst` | out | `float32_t*` | 输出向量 |
| `blockSize` | in | `uint32_t` | 向量长度 |

### 示例代码

```c
#include "arm_math.h"

float32_t a[4] = {1.0f, 2.0f, 3.0f, 4.0f};
float32_t b[4] = {2.0f, 2.0f, 2.0f, 2.0f};
float32_t dst[4];

arm_mult_f32(a, b, dst, 4);
// dst = {2.0f, 4.0f, 6.0f, 8.0f}
```

### 注意事项

无饱和或溢出问题，直接硬件浮点乘法。

---

### 3.2 arm_mult_q31

### 原型

```c
void arm_mult_q31(
    const q31_t *pSrcA,
    const q31_t *pSrcB,
    q31_t *pDst,
    uint32_t blockSize);
```

### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrcA` | in | `const q31_t*` | 乘数 Q31 向量 A |
| `pSrcB` | in | `const q31_t*` | 乘数 Q31 向量 B |
| `pDst` | out | `q31_t*` | 输出向量 |
| `blockSize` | in | `uint32_t` | 向量长度 |

### 示例代码

```c
q31_t a[4] = {0x20000000, 0x40000000, 0x60000000, 0x10000000};
q31_t b[4] = {0x20000000, 0x20000000, 0x20000000, 0x20000000};
q31_t dst[4];

arm_mult_q31(a, b, dst, 4);
// Q31 乘法: 0x20000000 * 0x20000000 = 0x04000000 (Q31 乘积自动缩放)
```

### 注意事项

Q31 定点乘法结果保留 31 位精度，自动做一次右移以保持 Q31 格式。结果饱和处理。

---

### 3.3 arm_mult_q15

### 原型

```c
void arm_mult_q15(
    const q15_t *pSrcA,
    const q15_t *pSrcB,
    q15_t *pDst,
    uint32_t blockSize);
```

### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrcA` | in | `const q15_t*` | 乘数 Q15 向量 A |
| `pSrcB` | in | `const q15_t*` | 乘数 Q15 向量 B |
| `pDst` | out | `q15_t*` | 输出向量 |
| `blockSize` | in | `uint32_t` | 向量长度 |

### 示例代码

```c
q15_t a[4] = {0x2000, 0x4000, 0x6000, 0x1000};
q15_t b[4] = {0x2000, 0x2000, 0x2000, 0x2000};
q15_t dst[4];

arm_mult_q15(a, b, dst, 4);
// Q15 乘法: 0x2000 * 0x2000 = 0x0400
```

---

### 3.4 arm_mult_q7

### 原型

```c
void arm_mult_q7(
    const q7_t *pSrcA,
    const q7_t *pSrcB,
    q7_t *pDst,
    uint32_t blockSize);
```

### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrcA` | in | `const q7_t*` | 乘数 Q7 向量 A |
| `pSrcB` | in | `const q7_t*` | 乘数 Q7 向量 B |
| `pDst` | out | `q7_t*` | 输出向量 |
| `blockSize` | in | `uint32_t` | 向量长度 |

### 示例代码

```c
q7_t a[4] = {0x20, 0x40, 0x60, 0x10};
q7_t b[4] = {0x20, 0x20, 0x20, 0x20};
q7_t dst[4];

arm_mult_q7(a, b, dst, 4);
// Q7 乘法: 0x20 * 0x20 = 0x04
```

---

## 4. arm_scale — 向量缩放

将输入向量的每个元素乘以一个标量。

- **f32** 版本：`pDst[n] = pSrc[n] * scale`
- **定点**版本：`pDst[n] = (pSrc[n] * scaleFract) << shift`

定点版本中实际的缩放因子为 `scaleFract * 2^(-shift)`：
- `scaleFract` 是 Q 格式的分数部分
- `shift` 为正时右移（缩小），为负时左移（放大）

### 4.1 arm_scale_f32

### 原型

```c
void arm_scale_f32(
    const float32_t *pSrc,
    float32_t scale,
    float32_t *pDst,
    uint32_t blockSize);
```

### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrc` | in | `const float32_t*` | 输入向量 |
| `scale` | in | `float32_t` | 浮点缩放因子 |
| `pDst` | out | `float32_t*` | 输出向量 |
| `blockSize` | in | `uint32_t` | 向量长度 |

### 示例代码

```c
#include "arm_math.h"

float32_t src[4] = {1.0f, 2.0f, 3.0f, 4.0f};
float32_t dst[4];

arm_scale_f32(src, 0.5f, dst, 4);
// dst = {0.5f, 1.0f, 1.5f, 2.0f}
```

---

### 4.2 arm_scale_q31

### 原型

```c
void arm_scale_q31(
    const q31_t *pSrc,
    q31_t scaleFract,
    int8_t shift,
    q31_t *pDst,
    uint32_t blockSize);
```

### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrc` | in | `const q31_t*` | 输入 Q31 向量 |
| `scaleFract` | in | `q31_t` | 缩放因子的分数部分（Q31 格式） |
| `shift` | in | `int8_t` | 移位位数（正=右移，负=左移） |
| `pDst` | out | `q31_t*` | 输出向量 |
| `blockSize` | in | `uint32_t` | 向量长度 |

### 示例代码

```c
q31_t src[4] = {0x20000000, 0x40000000, 0x60000000, 0x10000000};
q31_t dst[4];
q31_t scaleFract = 0x40000000;  // 0.5 in Q31
int8_t shift = 0;               // 最终缩放 = 0.5 * 2^0 = 0.5

arm_scale_q31(src, scaleFract, shift, dst, 4);
// dst[n] = src[n] * 0.5
// dst[0] = 0x10000000
```

### 注意事项

`scaleFract` 和 `shift` 配合使用的公式为：**实际缩放因子 = scaleFract × 2^(-shift)**。

- `shift = 0`：直接做 Q31 乘法 `pSrc * scaleFract`
- `shift > 0`：乘法后再右移，缩小数值
- `shift < 0`：乘法后再左移，放大数值（注意溢出风险）

典型用法：`arm_scale_q31(src, 0x7FFFFFFF, -1, dst, n)` 将输入放大 2 倍（左移 1 位后结果接近 `src * 2`）。

---

### 4.3 arm_scale_q15

### 原型

```c
void arm_scale_q15(
    const q15_t *pSrc,
    q15_t scaleFract,
    int8_t shift,
    q15_t *pDst,
    uint32_t blockSize);
```

### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrc` | in | `const q15_t*` | 输入 Q15 向量 |
| `scaleFract` | in | `q15_t` | 缩放因子的分数部分（Q15 格式） |
| `shift` | in | `int8_t` | 移位位数 |
| `pDst` | out | `q15_t*` | 输出向量 |
| `blockSize` | in | `uint32_t` | 向量长度 |

### 示例代码

```c
q15_t src[4] = {0x2000, 0x4000, 0x6000, 0x1000};
q15_t dst[4];
q15_t scaleFract = 0x4000;  // 0.5 in Q15
int8_t shift = 0;

arm_scale_q15(src, scaleFract, shift, dst, 4);
// dst[n] = src[n] * 0.5
// dst[0] = 0x1000
```

---

### 4.4 arm_scale_q7

### 原型

```c
void arm_scale_q7(
    const q7_t *pSrc,
    q7_t scaleFract,
    int8_t shift,
    q7_t *pDst,
    uint32_t blockSize);
```

### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrc` | in | `const q7_t*` | 输入 Q7 向量 |
| `scaleFract` | in | `q7_t` | 缩放因子的分数部分（Q7 格式） |
| `shift` | in | `int8_t` | 移位位数 |
| `pDst` | out | `q7_t*` | 输出向量 |
| `blockSize` | in | `uint32_t` | 向量长度 |

### 示例代码

```c
q7_t src[4] = {0x20, 0x40, 0x60, 0x10};
q7_t dst[4];
q7_t scaleFract = 0x40;  // 0.5 in Q7
int8_t shift = 0;

arm_scale_q7(src, scaleFract, shift, dst, 4);
// dst[n] = src[n] * 0.5
// dst[0] = 0x10
```

---

## 5. arm_abs — 绝对值

`pDst[n] = |pSrc[n]|`，对输入向量的每个元素取绝对值。

### 5.1 arm_abs_f32

### 原型

```c
void arm_abs_f32(
    const float32_t *pSrc,
    float32_t *pDst,
    uint32_t blockSize);
```

### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrc` | in | `const float32_t*` | 输入向量 |
| `pDst` | out | `float32_t*` | 输出向量 |
| `blockSize` | in | `uint32_t` | 向量长度 |

### 示例代码

```c
#include "arm_math.h"

float32_t src[4] = {-1.0f, 2.5f, -3.5f, 4.0f};
float32_t dst[4];

arm_abs_f32(src, dst, 4);
// dst = {1.0f, 2.5f, 3.5f, 4.0f}
```

---

### 5.2 arm_abs_q31

### 原型

```c
void arm_abs_q31(
    const q31_t *pSrc,
    q31_t *pDst,
    uint32_t blockSize);
```

### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrc` | in | `const q31_t*` | 输入 Q31 向量 |
| `pDst` | out | `q31_t*` | 输出向量 |
| `blockSize` | in | `uint32_t` | 向量长度 |

### 示例代码

```c
q31_t src[4] = {-0x40000000, 0x20000000, -0x10000000, 0x00000000};
q31_t dst[4];

arm_abs_q31(src, dst, 4);
// dst[0] = 0x40000000, dst[1] = 0x20000000
```

### 注意事项

Q31 最小值 `0x80000000`（即 -1.0）的绝对值没有对应的正数表示，饱和为 `0x7FFFFFFF`。

---

### 5.3 arm_abs_q15

### 原型

```c
void arm_abs_q15(
    const q15_t *pSrc,
    q15_t *pDst,
    uint32_t blockSize);
```

### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrc` | in | `const q15_t*` | 输入 Q15 向量 |
| `pDst` | out | `q15_t*` | 输出向量 |
| `blockSize` | in | `uint32_t` | 向量长度 |

### 示例代码

```c
q15_t src[4] = {-0x4000, 0x2000, -0x1000, 0x0000};
q15_t dst[4];

arm_abs_q15(src, dst, 4);
// dst[0] = 0x4000, dst[1] = 0x2000
```

---

### 5.4 arm_abs_q7

### 原型

```c
void arm_abs_q7(
    const q7_t *pSrc,
    q7_t *pDst,
    uint32_t blockSize);
```

### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrc` | in | `const q7_t*` | 输入 Q7 向量 |
| `pDst` | out | `q7_t*` | 输出向量 |
| `blockSize` | in | `uint32_t` | 向量长度 |

### 示例代码

```c
q7_t src[4] = {-0x40, 0x20, -0x10, 0x00};
q7_t dst[4];

arm_abs_q7(src, dst, 4);
// dst[0] = 0x40, dst[1] = 0x20
```

---

## 6. arm_negate — 取反

`pDst[n] = -pSrc[n]`，对输入向量的每个元素取相反数。

### 6.1 arm_negate_f32

### 原型

```c
void arm_negate_f32(
    const float32_t *pSrc,
    float32_t *pDst,
    uint32_t blockSize);
```

### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrc` | in | `const float32_t*` | 输入向量 |
| `pDst` | out | `float32_t*` | 输出向量 |
| `blockSize` | in | `uint32_t` | 向量长度 |

### 示例代码

```c
#include "arm_math.h"

float32_t src[4] = {1.0f, -2.5f, 3.5f, 0.0f};
float32_t dst[4];

arm_negate_f32(src, dst, 4);
// dst = {-1.0f, 2.5f, -3.5f, 0.0f}
```

---

### 6.2 arm_negate_q31

### 原型

```c
void arm_negate_q31(
    const q31_t *pSrc,
    q31_t *pDst,
    uint32_t blockSize);
```

### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrc` | in | `const q31_t*` | 输入 Q31 向量 |
| `pDst` | out | `q31_t*` | 输出向量 |
| `blockSize` | in | `uint32_t` | 向量长度 |

### 示例代码

```c
q31_t src[4] = {0x40000000, 0x80000000, 0x00000000, -0x20000000};
q31_t dst[4];

arm_negate_q31(src, dst, 4);
// dst[0] = -0x40000000
// dst[1] = 0x7FFFFFFF (饱和: 0x80000000 的绝对值不可表示)
```

### 注意事项

`0x80000000`（Q31 的 -1.0）取反后饱和为 `0x7FFFFFFF`。

---

### 6.3 arm_negate_q15

### 原型

```c
void arm_negate_q15(
    const q15_t *pSrc,
    q15_t *pDst,
    uint32_t blockSize);
```

### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrc` | in | `const q15_t*` | 输入 Q15 向量 |
| `pDst` | out | `q15_t*` | 输出向量 |
| `blockSize` | in | `uint32_t` | 向量长度 |

### 示例代码

```c
q15_t src[4] = {0x4000, 0x8000, 0x0000, -0x2000};
q15_t dst[4];

arm_negate_q15(src, dst, 4);
// dst[0] = -0x4000
// dst[1] = 0x7FFF (饱和)
```

---

### 6.4 arm_negate_q7

### 原型

```c
void arm_negate_q7(
    const q7_t *pSrc,
    q7_t *pDst,
    uint32_t blockSize);
```

### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrc` | in | `const q7_t*` | 输入 Q7 向量 |
| `pDst` | out | `q7_t*` | 输出向量 |
| `blockSize` | in | `uint32_t` | 向量长度 |

### 示例代码

```c
q7_t src[4] = {0x40, 0x80, 0x00, -0x20};
q7_t dst[4];

arm_negate_q7(src, dst, 4);
// dst[0] = -0x40
// dst[1] = 0x7F (饱和)
```

---

## 7. arm_offset — 加常数偏移

`pDst[n] = pSrc[n] + offset`，给输入向量的每个元素加上一个常数。

### 7.1 arm_offset_f32

### 原型

```c
void arm_offset_f32(
    const float32_t *pSrc,
    float32_t offset,
    float32_t *pDst,
    uint32_t blockSize);
```

### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrc` | in | `const float32_t*` | 输入向量 |
| `offset` | in | `float32_t` | 加的偏移常数 |
| `pDst` | out | `float32_t*` | 输出向量 |
| `blockSize` | in | `uint32_t` | 向量长度 |

### 示例代码

```c
#include "arm_math.h"

float32_t src[4] = {1.0f, 2.0f, 3.0f, 4.0f};
float32_t dst[4];

arm_offset_f32(src, 10.0f, dst, 4);
// dst = {11.0f, 12.0f, 13.0f, 14.0f}
```

---

### 7.2 arm_offset_q31

### 原型

```c
void arm_offset_q31(
    const q31_t *pSrc,
    q31_t offset,
    q31_t *pDst,
    uint32_t blockSize);
```

### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrc` | in | `const q31_t*` | 输入 Q31 向量 |
| `offset` | in | `q31_t` | Q31 格式的偏移常数 |
| `pDst` | out | `q31_t*` | 输出向量 |
| `blockSize` | in | `uint32_t` | 向量长度 |

### 示例代码

```c
q31_t src[4] = {0x10000000, 0x20000000, 0x30000000, 0x40000000};
q31_t dst[4];

arm_offset_q31(src, 0x08000000, dst, 4);
// dst[0] = 0x18000000
```

### 注意事项

加法结果饱和处理，不会回绕。

---

### 7.3 arm_offset_q15

### 原型

```c
void arm_offset_q15(
    const q15_t *pSrc,
    q15_t offset,
    q15_t *pDst,
    uint32_t blockSize);
```

### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrc` | in | `const q15_t*` | 输入 Q15 向量 |
| `offset` | in | `q15_t` | Q15 格式的偏移常数 |
| `pDst` | out | `q15_t*` | 输出向量 |
| `blockSize` | in | `uint32_t` | 向量长度 |

### 示例代码

```c
q15_t src[4] = {0x1000, 0x2000, 0x3000, 0x4000};
q15_t dst[4];

arm_offset_q15(src, 0x0800, dst, 4);
// dst[0] = 0x1800
```

---

### 7.4 arm_offset_q7

### 原型

```c
void arm_offset_q7(
    const q7_t *pSrc,
    q7_t offset,
    q7_t *pDst,
    uint32_t blockSize);
```

### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrc` | in | `const q7_t*` | 输入 Q7 向量 |
| `offset` | in | `q7_t` | Q7 格式的偏移常数 |
| `pDst` | out | `q7_t*` | 输出向量 |
| `blockSize` | in | `uint32_t` | 向量长度 |

### 示例代码

```c
q7_t src[4] = {0x10, 0x20, 0x30, 0x40};
q7_t dst[4];

arm_offset_q7(src, 0x08, dst, 4);
// dst[0] = 0x18
```

---

## 8. arm_dot_prod — 向量点积

`result = Σ(pSrcA[n] * pSrcB[n])`，计算两个向量的点积（内积）。

不同数据类型的累加器位数不同，以防止溢出：

| 类型 | 输入精度 | 累加器 |
|------|---------|--------|
| f32  | 32-bit 浮点 | `float32_t` |
| q31  | 32-bit 定点 | `q63_t`（64位） |
| q15  | 16-bit 定点 | `q63_t`（64位） |
| q7   | 8-bit 定点 | `q31_t`（32位） |

### 8.1 arm_dot_prod_f32

### 原型

```c
void arm_dot_prod_f32(
    const float32_t *pSrcA,
    const float32_t *pSrcB,
    uint32_t blockSize,
    float32_t *result);
```

### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrcA` | in | `const float32_t*` | 输入向量 A |
| `pSrcB` | in | `const float32_t*` | 输入向量 B |
| `blockSize` | in | `uint32_t` | 向量长度 |
| `result` | out | `float32_t*` | 点积结果（注意是指针） |

### 示例代码

```c
#include "arm_math.h"

float32_t a[4] = {1.0f, 2.0f, 3.0f, 4.0f};
float32_t b[4] = {1.0f, 1.0f, 1.0f, 1.0f};
float32_t result;

arm_dot_prod_f32(a, b, 4, &result);
// result = 1.0 + 2.0 + 3.0 + 4.0 = 10.0f
```

---

### 8.2 arm_dot_prod_q31

### 原型

```c
void arm_dot_prod_q31(
    const q31_t *pSrcA,
    const q31_t *pSrcB,
    uint32_t blockSize,
    q63_t *result);
```

### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrcA` | in | `const q31_t*` | 输入 Q31 向量 A |
| `pSrcB` | in | `const q31_t*` | 输入 Q31 向量 B |
| `blockSize` | in | `uint32_t` | 向量长度 |
| `result` | out | `q63_t*` | 64 位累加结果 |

### 示例代码

```c
q31_t a[4] = {0x10000000, 0x20000000, 0x30000000, 0x40000000};
q31_t b[4] = {0x10000000, 0x10000000, 0x10000000, 0x10000000};
q63_t result;

arm_dot_prod_q31(a, b, 4, &result);
// result = sum of (a[n] * b[n]) 以 q63 累加
```

### 注意事项

Q31 定点乘法会产生 64 位中间结果，累加器使用 `q63_t`（有符号 64 位整数）防止溢出。乘积本身执行了 Q31 格式缩放（右移 31 位）。

---

### 8.3 arm_dot_prod_q15

### 原型

```c
void arm_dot_prod_q15(
    const q15_t *pSrcA,
    const q15_t *pSrcB,
    uint32_t blockSize,
    q63_t *result);
```

### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrcA` | in | `const q15_t*` | 输入 Q15 向量 A |
| `pSrcB` | in | `const q15_t*` | 输入 Q15 向量 B |
| `blockSize` | in | `uint32_t` | 向量长度 |
| `result` | out | `q63_t*` | 64 位累加结果 |

### 示例代码

```c
q15_t a[4] = {0x1000, 0x2000, 0x3000, 0x4000};
q15_t b[4] = {0x1000, 0x1000, 0x1000, 0x1000};
q63_t result;

arm_dot_prod_q15(a, b, 4, &result);
```

### 注意事项

两个 Q15 数相乘为 32 位结果，累加在 64 位寄存器中进行，防止中间溢出。

---

### 8.4 arm_dot_prod_q7

### 原型

```c
void arm_dot_prod_q7(
    const q7_t *pSrcA,
    const q7_t *pSrcB,
    uint32_t blockSize,
    q31_t *result);
```

### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrcA` | in | `const q7_t*` | 输入 Q7 向量 A |
| `pSrcB` | in | `const q7_t*` | 输入 Q7 向量 B |
| `blockSize` | in | `uint32_t` | 向量长度 |
| `result` | out | `q31_t*` | 32 位累加结果 |

### 示例代码

```c
q7_t a[4] = {0x10, 0x20, 0x30, 0x40};
q7_t b[4] = {0x10, 0x10, 0x10, 0x10};
q31_t result;

arm_dot_prod_q7(a, b, 4, &result);
```

### 注意事项

两个 Q7 数相乘为 16 位结果，累加使用 `q31_t`（32 位）足够。

---

## 9. arm_shift — 算术移位

`pDst[n] = pSrc[n] << shiftBits`，仅定点数版本（`q31`/`q15`/`q7`）。

- `shiftBits > 0`：左移（放大）
- `shiftBits < 0`：右移（缩小，算术右移保留符号位）

### 9.1 arm_shift_q31

### 原型

```c
void arm_shift_q31(
    const q31_t *pSrc,
    int8_t shiftBits,
    q31_t *pDst,
    uint32_t blockSize);
```

### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrc` | in | `const q31_t*` | 输入 Q31 向量 |
| `shiftBits` | in | `int8_t` | 移位位数（正=左移，负=右移） |
| `pDst` | out | `q31_t*` | 输出向量 |
| `blockSize` | in | `uint32_t` | 向量长度 |

### 示例代码

```c
#include "arm_math.h"

q31_t src[4] = {0x10000000, 0x20000000, 0x40000000, 0x80000000};
q31_t dst[4];

arm_shift_q31(src, 1, dst, 4);
// dst[0] = 0x20000000  (左移1位，放大2倍)
// dst[3] = 0x7FFFFFFF  (饱和: 0x80000000 << 1 溢出)

arm_shift_q31(src, -1, dst, 4);
// dst[0] = 0x08000000  (右移1位，缩小2倍)
```

### 注意事项

左移可能导致饱和：结果饱和到 `0x7FFFFFFF`（正）或 `0x80000000`（负）。
右移是算术右移，符号位自动扩展。

---

### 9.2 arm_shift_q15

### 原型

```c
void arm_shift_q15(
    const q15_t *pSrc,
    int8_t shiftBits,
    q15_t *pDst,
    uint32_t blockSize);
```

### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrc` | in | `const q15_t*` | 输入 Q15 向量 |
| `shiftBits` | in | `int8_t` | 移位位数 |
| `pDst` | out | `q15_t*` | 输出向量 |
| `blockSize` | in | `uint32_t` | 向量长度 |

### 示例代码

```c
q15_t src[4] = {0x1000, 0x2000, 0x4000, 0x8000};
q15_t dst[4];

arm_shift_q15(src, 1, dst, 4);
// dst[0] = 0x2000, dst[3] = 0x7FFF (饱和)

arm_shift_q15(src, -1, dst, 4);
// dst[0] = 0x0800, dst[3] = 0xC000 (算术右移)
```

---

### 9.3 arm_shift_q7

### 原型

```c
void arm_shift_q7(
    const q7_t *pSrc,
    int8_t shiftBits,
    q7_t *pDst,
    uint32_t blockSize);
```

### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrc` | in | `const q7_t*` | 输入 Q7 向量 |
| `shiftBits` | in | `int8_t` | 移位位数 |
| `pDst` | out | `q7_t*` | 输出向量 |
| `blockSize` | in | `uint32_t` | 向量长度 |

### 示例代码

```c
q7_t src[4] = {0x10, 0x20, 0x40, 0x80};
q7_t dst[4];

arm_shift_q7(src, 1, dst, 4);
// dst[0] = 0x20, dst[3] = 0x7F (饱和)

arm_shift_q7(src, -1, dst, 4);
// dst[0] = 0x08
```

---

## 数据类型选型建议

| 场景 | 推荐类型 | 原因 |
|------|---------|------|
| 有 FPU（GD32F303） | `f32` | 硬件浮点加速，无溢出/饱和问题 |
| ADC/DAC 原始数据 | `q15` 或 `q7` | 数据位宽匹配，节省存储和带宽 |
| 高精度定点运算 | `q31` | 32 位定点精度，适合音频/控制环路 |
| 大块数据批量处理 | `q15` 或 `q7` | 内存占用减半/减四分之三，SIMD 指令可并行处理 |
| 点积/滤波器累加 | 优先 `f32` | 64 位定点累加器需额外注意溢出 |

> **注意**：所有定点运算的结果都经过饱和处理。如果确定不会溢出，可以避免额外的判断开销——在性能敏感场合可考虑手动用 `f32` 替代定点方案。
