# CMSIS-DSP 矩阵函数 (Matrix Functions)

## 概述

矩阵函数提供完整的矩阵运算能力，包括加、减、乘、转置、缩放、复数乘法和求逆。所有矩阵函数均通过 `arm_matrix_instance_*` 结构体操作，支持 **f32**（单精度浮点）、**q31**（Q31 定点）、**q15**（Q15 定点）和 **f64**（双精度浮点，仅求逆）四种数据类型。

**GD32F303 (Cortex-M4F)** 带有 FPU 和 SIMD 指令，浮点矩阵运算可获得硬件加速；定点版本适用于无 FPU 或存储受限场景。

### 矩阵存储格式

矩阵数据按 **行优先（row-major）** 存储：元素 `(i, j)` 在数组中的索引为 `pData[i * numCols + j]`。

```
例如 2×3 矩阵：
    | a00  a01  a02 |
    | a10  a11  a12 |
内存布局：{a00, a01, a02, a10, a11, a12}
```

### 尺寸检查

所有矩阵函数默认执行尺寸检查，通过宏 `ARM_MATH_MATRIX_CHECK` 启用。尺寸不匹配时返回 `ARM_MATH_SIZE_MISMATCH`，否则返回 `ARM_MATH_SUCCESS`。

---

## 1. 数据结构

### arm_matrix_instance_f32

浮点矩阵实例结构体。

```c
typedef struct {
    uint16_t  numRows;    /* 矩阵行数 */
    uint16_t  numCols;    /* 矩阵列数 */
    float32_t *pData;     /* 指向矩阵数据数组的指针 */
} arm_matrix_instance_f32;
```

### arm_matrix_instance_f64

双精度浮点矩阵实例结构体（仅用于 `arm_mat_inverse_f64`）。

```c
typedef struct {
    uint16_t  numRows;
    uint16_t  numCols;
    float64_t *pData;
} arm_matrix_instance_f64;
```

### arm_matrix_instance_q31

Q31 定点矩阵实例结构体。

```c
typedef struct {
    uint16_t numRows;
    uint16_t numCols;
    q31_t    *pData;
} arm_matrix_instance_q31;
```

### arm_matrix_instance_q15

Q15 定点矩阵实例结构体。

```c
typedef struct {
    uint16_t numRows;
    uint16_t numCols;
    q15_t    *pData;
} arm_matrix_instance_q15;
```

### 手动初始化示例

结构体可手动初始化（适合放入 const 段）：

```c
#define NROWS 3
#define NCOLS 3
float32_t data[9] = {1,2,3, 4,5,6, 7,8,9};
const arm_matrix_instance_f32 mat = {NROWS, NCOLS, data};
```

---

## 2. 初始化函数

### arm_mat_init_f32

初始化浮点矩阵实例结构体。

#### 原型

```c
void arm_mat_init_f32(
    arm_matrix_instance_f32 *S,
    uint16_t nRows,
    uint16_t nColumns,
    float32_t *pData);
```

#### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `S` | in/out | `arm_matrix_instance_f32*` | 要初始化的矩阵实例 |
| `nRows` | in | `uint16_t` | 矩阵行数 |
| `nColumns` | in | `uint16_t` | 矩阵列数 |
| `pData` | in | `float32_t*` | 指向矩阵数据数组的指针 |

#### 返回值

无

#### 示例代码

```c
#include "arm_math.h"

float32_t mat_data[9];
arm_matrix_instance_f32 mat;

arm_mat_init_f32(&mat, 3, 3, mat_data);

// 填充数据（row-major）
mat_data[0] = 1.0f; mat_data[1] = 2.0f; mat_data[2] = 3.0f;
mat_data[3] = 4.0f; mat_data[4] = 5.0f; mat_data[5] = 6.0f;
mat_data[6] = 7.0f; mat_data[7] = 8.0f; mat_data[8] = 9.0f;
// 等价于：
//   | 1  2  3 |
//   | 4  5  6 |
//   | 7  8  9 |
```

#### 注意事项

初始化函数仅设置结构体字段，不分配内存。`pData` 必须指向已分配的缓冲区，缓冲区大小至少为 `nRows * nCols * sizeof(float32_t)`。

---

### arm_mat_init_q31

初始化 Q31 定点矩阵实例结构体。

#### 原型

```c
void arm_mat_init_q31(
    arm_matrix_instance_q31 *S,
    uint16_t nRows,
    uint16_t nColumns,
    q31_t *pData);
```

#### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `S` | in/out | `arm_matrix_instance_q31*` | 要初始化的矩阵实例 |
| `nRows` | in | `uint16_t` | 矩阵行数 |
| `nColumns` | in | `uint16_t` | 矩阵列数 |
| `pData` | in | `q31_t*` | 指向 Q31 数据数组的指针 |

#### 返回值

无

#### 示例代码

```c
#include "arm_math.h"

q31_t mat_data[6];
arm_matrix_instance_q31 mat;

arm_mat_init_q31(&mat, 2, 3, mat_data);

// 2×3 Q31 矩阵
mat_data[0] = 0x40000000;  /* 0.5 */
mat_data[1] = 0x20000000;  /* 0.25 */
mat_data[2] = 0x10000000;  /* 0.125 */
mat_data[3] = 0x60000000;  /* 0.75 */
mat_data[4] = 0x08000000;  /* 0.0625 */
mat_data[5] = 0x04000000;  /* 0.03125 */
```

#### 注意事项

Q31 格式值域为 `[-1, 1)`，`0x40000000` 等价于十进制的 0.5。

---

### arm_mat_init_q15

初始化 Q15 定点矩阵实例结构体。

#### 原型

```c
void arm_mat_init_q15(
    arm_matrix_instance_q15 *S,
    uint16_t nRows,
    uint16_t nColumns,
    q15_t *pData);
```

#### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `S` | in/out | `arm_matrix_instance_q15*` | 要初始化的矩阵实例 |
| `nRows` | in | `uint16_t` | 矩阵行数 |
| `nColumns` | in | `uint16_t` | 矩阵列数 |
| `pData` | in | `q15_t*` | 指向 Q15 数据数组的指针 |

#### 返回值

无

#### 示例代码

```c
#include "arm_math.h"

q15_t mat_data[4];
arm_matrix_instance_q15 mat;

arm_mat_init_q15(&mat, 2, 2, mat_data);

// 2×2 Q15 矩阵
mat_data[0] = 0x4000;  /* 0.5 */
mat_data[1] = 0x2000;  /* 0.25 */
mat_data[2] = 0x6000;  /* 0.75 */
mat_data[3] = 0x1000;  /* 0.125 */
```

---

## 3. 矩阵加法

### arm_mat_add_f32

浮点矩阵加法：`pDst = pSrcA + pSrcB`（逐元素加法）。

#### 原型

```c
arm_status arm_mat_add_f32(
    const arm_matrix_instance_f32 *pSrcA,
    const arm_matrix_instance_f32 *pSrcB,
    arm_matrix_instance_f32 *pDst);
```

#### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrcA` | in | `const arm_matrix_instance_f32*` | 第一个输入矩阵 |
| `pSrcB` | in | `const arm_matrix_instance_f32*` | 第二个输入矩阵 |
| `pDst` | out | `arm_matrix_instance_f32*` | 输出矩阵 |

#### 返回值

| 返回值 | 说明 |
|--------|------|
| `ARM_MATH_SUCCESS` (0) | 运算成功 |
| `ARM_MATH_SIZE_MISMATCH` | 矩阵尺寸不匹配（行列数不相等） |

#### 示例代码

```c
#include "arm_math.h"

float32_t a_data[4] = {1.0f, 2.0f, 3.0f, 4.0f};
float32_t b_data[4] = {5.0f, 6.0f, 7.0f, 8.0f};
float32_t dst_data[4];

arm_matrix_instance_f32 matA = {2, 2, a_data};
arm_matrix_instance_f32 matB = {2, 2, b_data};
arm_matrix_instance_f32 matDst = {2, 2, dst_data};

arm_status status = arm_mat_add_f32(&matA, &matB, &matDst);
// 成功: status == ARM_MATH_SUCCESS
// 结果: dst_data = {6, 8, 10, 12}
//    |1 2|   |5 6|   | 6  8|
//    |3 4| + |7 8| = |10 12|
```

#### 注意事项

三个矩阵的行数和列数必须完全相同。允许 `pDst` 与 `pSrcA` 或 `pSrcB` 指向同一结构体（原地运算），但底层数据缓冲区必须足够大。

---

### arm_mat_add_q31

Q31 定点矩阵加法。

#### 原型

```c
arm_status arm_mat_add_q31(
    const arm_matrix_instance_q31 *pSrcA,
    const arm_matrix_instance_q31 *pSrcB,
    arm_matrix_instance_q31 *pDst);
```

#### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrcA` | in | `const arm_matrix_instance_q31*` | 第一个输入 Q31 矩阵 |
| `pSrcB` | in | `const arm_matrix_instance_q31*` | 第二个输入 Q31 矩阵 |
| `pDst` | out | `arm_matrix_instance_q31*` | 输出 Q31 矩阵 |

#### 返回值

`ARM_MATH_SUCCESS` 或 `ARM_MATH_SIZE_MISMATCH`。

#### 示例代码

```c
#include "arm_math.h"

q31_t a_data[4] = {0x20000000, 0x30000000, 0x40000000, 0x10000000};
q31_t b_data[4] = {0x10000000, 0x10000000, 0x10000000, 0x10000000};
q31_t dst_data[4];

arm_matrix_instance_q31 matA = {2, 2, a_data};
arm_matrix_instance_q31 matB = {2, 2, b_data};
arm_matrix_instance_q31 matDst = {2, 2, dst_data};

arm_mat_add_q31(&matA, &matB, &matDst);
// dst_data[0] = 0x30000000
```

#### 注意事项

Q31 加法结果饱和处理，不会回绕。若结果超出 `[-1, 1)` 范围，饱和到 `0x7FFFFFFF` 或 `0x80000000`。

---

### arm_mat_add_q15

Q15 定点矩阵加法。

#### 原型

```c
arm_status arm_mat_add_q15(
    const arm_matrix_instance_q15 *pSrcA,
    const arm_matrix_instance_q15 *pSrcB,
    arm_matrix_instance_q15 *pDst);
```

#### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrcA` | in | `const arm_matrix_instance_q15*` | 第一个输入 Q15 矩阵 |
| `pSrcB` | in | `const arm_matrix_instance_q15*` | 第二个输入 Q15 矩阵 |
| `pDst` | out | `arm_matrix_instance_q15*` | 输出 Q15 矩阵 |

#### 返回值

`ARM_MATH_SUCCESS` 或 `ARM_MATH_SIZE_MISMATCH`。

#### 示例代码

```c
#include "arm_math.h"

q15_t a_data[4] = {0x2000, 0x3000, 0x4000, 0x1000};
q15_t b_data[4] = {0x1000, 0x1000, 0x1000, 0x1000};
q15_t dst_data[4];

arm_matrix_instance_q15 matA = {2, 2, a_data};
arm_matrix_instance_q15 matB = {2, 2, b_data};
arm_matrix_instance_q15 matDst = {2, 2, dst_data};

arm_mat_add_q15(&matA, &matB, &matDst);
// dst_data[0] = 0x3000
```

---

## 4. 矩阵减法

### arm_mat_sub_f32

浮点矩阵减法：`pDst = pSrcA - pSrcB`（逐元素减法）。

#### 原型

```c
arm_status arm_mat_sub_f32(
    const arm_matrix_instance_f32 *pSrcA,
    const arm_matrix_instance_f32 *pSrcB,
    arm_matrix_instance_f32 *pDst);
```

#### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrcA` | in | `const arm_matrix_instance_f32*` | 被减数矩阵 |
| `pSrcB` | in | `const arm_matrix_instance_f32*` | 减数矩阵 |
| `pDst` | out | `arm_matrix_instance_f32*` | 输出矩阵 |

#### 返回值

`ARM_MATH_SUCCESS` 或 `ARM_MATH_SIZE_MISMATCH`。

#### 示例代码

```c
#include "arm_math.h"

float32_t a_data[4] = {10.0f, 20.0f, 30.0f, 40.0f};
float32_t b_data[4] = {1.0f, 2.0f, 3.0f, 4.0f};
float32_t dst_data[4];

arm_matrix_instance_f32 matA = {2, 2, a_data};
arm_matrix_instance_f32 matB = {2, 2, b_data};
arm_matrix_instance_f32 matDst = {2, 2, dst_data};

arm_mat_sub_f32(&matA, &matB, &matDst);
// dst_data = {9, 18, 27, 36}
//    |10 20|   |1 2|   | 9 18|
//    |30 40| - |3 4| = |27 36|
```

---

### arm_mat_sub_q31

Q31 定点矩阵减法。

#### 原型

```c
arm_status arm_mat_sub_q31(
    const arm_matrix_instance_q31 *pSrcA,
    const arm_matrix_instance_q31 *pSrcB,
    arm_matrix_instance_q31 *pDst);
```

#### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrcA` | in | `const arm_matrix_instance_q31*` | 被减数 Q31 矩阵 |
| `pSrcB` | in | `const arm_matrix_instance_q31*` | 减数 Q31 矩阵 |
| `pDst` | out | `arm_matrix_instance_q31*` | 输出 Q31 矩阵 |

#### 返回值

`ARM_MATH_SUCCESS` 或 `ARM_MATH_SIZE_MISMATCH`。

#### 示例代码

```c
#include "arm_math.h"

q31_t a_data[4] = {0x40000000, 0x30000000, 0x20000000, 0x10000000};
q31_t b_data[4] = {0x10000000, 0x10000000, 0x10000000, 0x10000000};
q31_t dst_data[4];

arm_matrix_instance_q31 matA = {2, 2, a_data};
arm_matrix_instance_q31 matB = {2, 2, b_data};
arm_matrix_instance_q31 matDst = {2, 2, dst_data};

arm_mat_sub_q31(&matA, &matB, &matDst);
// dst_data[0] = 0x30000000
```

---

### arm_mat_sub_q15

Q15 定点矩阵减法。

#### 原型

```c
arm_status arm_mat_sub_q15(
    const arm_matrix_instance_q15 *pSrcA,
    const arm_matrix_instance_q15 *pSrcB,
    arm_matrix_instance_q15 *pDst);
```

#### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrcA` | in | `const arm_matrix_instance_q15*` | 被减数 Q15 矩阵 |
| `pSrcB` | in | `const arm_matrix_instance_q15*` | 减数 Q15 矩阵 |
| `pDst` | out | `arm_matrix_instance_q15*` | 输出 Q15 矩阵 |

#### 返回值

`ARM_MATH_SUCCESS` 或 `ARM_MATH_SIZE_MISMATCH`。

#### 示例代码

```c
#include "arm_math.h"

q15_t a_data[4] = {0x5000, 0x4000, 0x3000, 0x2000};
q15_t b_data[4] = {0x1000, 0x1000, 0x1000, 0x1000};
q15_t dst_data[4];

arm_matrix_instance_q15 matA = {2, 2, a_data};
arm_matrix_instance_q15 matB = {2, 2, b_data};
arm_matrix_instance_q15 matDst = {2, 2, dst_data};

arm_mat_sub_q15(&matA, &matB, &matDst);
// dst_data[0] = 0x4000
```

---

## 5. 矩阵乘法

### arm_mat_mult_f32

浮点矩阵乘法：`pDst = pSrcA * pSrcB`（标准矩阵乘积）。

要求 pSrcA 的列数等于 pSrcB 的行数。若 A 为 M×K，B 为 K×N，则 pDst 为 M×N。

#### 原型

```c
arm_status arm_mat_mult_f32(
    const arm_matrix_instance_f32 *pSrcA,
    const arm_matrix_instance_f32 *pSrcB,
    arm_matrix_instance_f32 *pDst);
```

#### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrcA` | in | `const arm_matrix_instance_f32*` | 输入矩阵 A（M×K） |
| `pSrcB` | in | `const arm_matrix_instance_f32*` | 输入矩阵 B（K×N） |
| `pDst` | out | `arm_matrix_instance_f32*` | 输出矩阵（M×N） |

#### 返回值

| 返回值 | 说明 |
|--------|------|
| `ARM_MATH_SUCCESS` | 运算成功 |
| `ARM_MATH_SIZE_MISMATCH` | 矩阵尺寸不匹配 |

#### 示例代码

```c
#include "arm_math.h"

/*  A (2×3)          B (3×2)        C (2×2)
 *  |1 2 3|          |7  8|        | 58  64|
 *  |4 5 6|    ×     |9 10|    =   |139 154|
 *                   |11 12|
 */
float32_t a_data[6] = {1,2,3, 4,5,6};
float32_t b_data[6] = {7,8, 9,10, 11,12};
float32_t dst_data[4];

arm_matrix_instance_f32 matA = {2, 3, a_data};
arm_matrix_instance_f32 matB = {3, 2, b_data};
arm_matrix_instance_f32 matDst = {2, 2, dst_data};

arm_mat_mult_f32(&matA, &matB, &matDst);
// dst_data = {58, 64, 139, 154}
// C[0][0] = 1*7 + 2*9 + 3*11 = 58
// C[0][1] = 1*8 + 2*10 + 3*12 = 64
// C[1][0] = 4*7 + 5*9 + 6*11 = 139
// C[1][1] = 4*8 + 5*10 + 6*12 = 154
```

#### 注意事项

`pDst` 的尺寸应在调用前正确设置（M 行 N 列）。`pDst` 不能与 `pSrcA` 或 `pSrcB` 相同（不支持原地运算）。

---

### arm_mat_mult_q31

Q31 定点矩阵乘法。

#### 原型

```c
arm_status arm_mat_mult_q31(
    const arm_matrix_instance_q31 *pSrcA,
    const arm_matrix_instance_q31 *pSrcB,
    arm_matrix_instance_q31 *pDst);
```

#### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrcA` | in | `const arm_matrix_instance_q31*` | 输入 Q31 矩阵 A（M×K） |
| `pSrcB` | in | `const arm_matrix_instance_q31*` | 输入 Q31 矩阵 B（K×N） |
| `pDst` | out | `arm_matrix_instance_q31*` | 输出 Q31 矩阵（M×N） |

#### 返回值

`ARM_MATH_SUCCESS` 或 `ARM_MATH_SIZE_MISMATCH`。

#### 示例代码

```c
#include "arm_math.h"

/* Q31 2×2 矩阵乘法 */
q31_t a_data[4] = {0x40000000, 0x20000000,  /* 0.5, 0.25 */
                   0x10000000, 0x30000000};  /* 0.125, 0.375 */
q31_t b_data[4] = {0x20000000, 0x40000000,  /* 0.25, 0.5 */
                   0x30000000, 0x10000000};  /* 0.375, 0.125 */
q31_t dst_data[4];

arm_matrix_instance_q31 matA = {2, 2, a_data};
arm_matrix_instance_q31 matB = {2, 2, b_data};
arm_matrix_instance_q31 matDst = {2, 2, dst_data};

arm_mat_mult_q31(&matA, &matB, &matDst);
// C[0][0] = 0.5*0.25 + 0.25*0.375 = 0.125 + 0.09375 = 0.21875
```

#### 注意事项

Q31 乘法使用 64 位累加器，每次乘法后自动做 Q31 格式缩放（右移 31 位）。

---

### arm_mat_mult_q15

Q15 定点矩阵乘法。

#### 原型

```c
arm_status arm_mat_mult_q15(
    const arm_matrix_instance_q15 *pSrcA,
    const arm_matrix_instance_q15 *pSrcB,
    arm_matrix_instance_q15 *pDst,
    q15_t *pState);
```

#### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrcA` | in | `const arm_matrix_instance_q15*` | 输入 Q15 矩阵 A（M×K） |
| `pSrcB` | in | `const arm_matrix_instance_q15*` | 输入 Q15 矩阵 B（K×N） |
| `pDst` | out | `arm_matrix_instance_q15*` | 输出 Q15 矩阵（M×N） |
| `pState` | in | `q15_t*` | 临时缓冲区，大小至少为 `2*K` 个 q15_t |

#### 返回值

`ARM_MATH_SUCCESS` 或 `ARM_MATH_SIZE_MISMATCH`。

#### 示例代码

```c
#include "arm_math.h"

q15_t a_data[4] = {0x4000, 0x2000, 0x1000, 0x3000};
q15_t b_data[4] = {0x2000, 0x4000, 0x3000, 0x1000};
q15_t dst_data[4];
q15_t state[4];  /* 2 * K = 2 * 2 = 4 */

arm_matrix_instance_q15 matA = {2, 2, a_data};
arm_matrix_instance_q15 matB = {2, 2, b_data};
arm_matrix_instance_q15 matDst = {2, 2, dst_data};

arm_mat_mult_q15(&matA, &matB, &matDst, state);
```

#### 注意事项

`pState` 是临时工作缓冲区，由调用者提供，大小至少为 `2 * K` 个 q15_t 元素（K 是 A 的列数 / B 的行数）。

---

### arm_mat_mult_fast_q31

Q31 快速矩阵乘法（SIMD 优化，适用于 Cortex-M3/M4）。

#### 原型

```c
arm_status arm_mat_mult_fast_q31(
    const arm_matrix_instance_q31 *pSrcA,
    const arm_matrix_instance_q31 *pSrcB,
    arm_matrix_instance_q31 *pDst);
```

#### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrcA` | in | `const arm_matrix_instance_q31*` | 输入 Q31 矩阵 A |
| `pSrcB` | in | `const arm_matrix_instance_q31*` | 输入 Q31 矩阵 B |
| `pDst` | out | `arm_matrix_instance_q31*` | 输出 Q31 矩阵 |

#### 返回值

`ARM_MATH_SUCCESS` 或 `ARM_MATH_SIZE_MISMATCH`。

#### 示例代码

```c
#include "arm_math.h"

q31_t a_data[4] = {0x40000000, 0x20000000, 0x10000000, 0x30000000};
q31_t b_data[4] = {0x20000000, 0x40000000, 0x30000000, 0x10000000};
q31_t dst_data[4];

arm_matrix_instance_q31 matA = {2, 2, a_data};
arm_matrix_instance_q31 matB = {2, 2, b_data};
arm_matrix_instance_q31 matDst = {2, 2, dst_data};

arm_mat_mult_fast_q31(&matA, &matB, &matDst);
```

#### 注意事项

相比 `arm_mat_mult_q31`，fast 版本利用 SMUAD 指令并行执行 16 位乘法，速度更快，但内部精度略有不同（使用 16×16 乘法替代 32×32 乘法）。

---

### arm_mat_mult_fast_q15

Q15 快速矩阵乘法（SIMD 优化，适用于 Cortex-M3/M4）。

#### 原型

```c
arm_status arm_mat_mult_fast_q15(
    const arm_matrix_instance_q15 *pSrcA,
    const arm_matrix_instance_q15 *pSrcB,
    arm_matrix_instance_q15 *pDst,
    q15_t *pState);
```

#### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrcA` | in | `const arm_matrix_instance_q15*` | 输入 Q15 矩阵 A |
| `pSrcB` | in | `const arm_matrix_instance_q15*` | 输入 Q15 矩阵 B |
| `pDst` | out | `arm_matrix_instance_q15*` | 输出 Q15 矩阵 |
| `pState` | in | `q15_t*` | 临时缓冲区，大小至少为 `2*K` 个 q15_t |

#### 返回值

`ARM_MATH_SUCCESS` 或 `ARM_MATH_SIZE_MISMATCH`。

#### 示例代码

```c
#include "arm_math.h"

q15_t a_data[4] = {0x4000, 0x2000, 0x1000, 0x3000};
q15_t b_data[4] = {0x2000, 0x4000, 0x3000, 0x1000};
q15_t dst_data[4];
q15_t state[4];

arm_matrix_instance_q15 matA = {2, 2, a_data};
arm_matrix_instance_q15 matB = {2, 2, b_data};
arm_matrix_instance_q15 matDst = {2, 2, dst_data};

arm_mat_mult_fast_q15(&matA, &matB, &matDst, state);
```

#### 注意事项

fast 版本利用 SMLAD 指令实现双 16 位乘法并行累加。与标准版本结果在数值上略有差异（饱和行为不同）。

---

## 6. 矩阵转置

### arm_mat_trans_f32

浮点矩阵转置：`pDst[i][j] = pSrc[j][i]`。

#### 原型

```c
arm_status arm_mat_trans_f32(
    const arm_matrix_instance_f32 *pSrc,
    arm_matrix_instance_f32 *pDst);
```

#### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrc` | in | `const arm_matrix_instance_f32*` | 输入矩阵（M×N） |
| `pDst` | out | `arm_matrix_instance_f32*` | 输出矩阵（N×M） |

#### 返回值

`ARM_MATH_SUCCESS` 或 `ARM_MATH_SIZE_MISMATCH`（源矩阵行数 ≠ 目标矩阵列数，或源矩阵列数 ≠ 目标矩阵行数）。

#### 示例代码

```c
#include "arm_math.h"

float32_t src_data[6] = {1,2,3, 4,5,6};  /* 2×3 */
float32_t dst_data[6];                     /* 3×2 */

arm_matrix_instance_f32 matSrc = {2, 3, src_data};
arm_matrix_instance_f32 matDst = {3, 2, dst_data};

arm_mat_trans_f32(&matSrc, &matDst);
// dst_data = {1,4, 2,5, 3,6}
//    |1 2 3|^T    |1 4|
//    |4 5 6|   =  |2 5|
//                 |3 6|
```

#### 注意事项

`pDst` 的行数必须等于 `pSrc` 的列数，列数必须等于 `pSrc` 的行数。`pDst` 与 `pSrc` 不能指向同一结构体。

---

### arm_mat_trans_q31

Q31 定点矩阵转置。

#### 原型

```c
arm_status arm_mat_trans_q31(
    const arm_matrix_instance_q31 *pSrc,
    arm_matrix_instance_q31 *pDst);
```

#### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrc` | in | `const arm_matrix_instance_q31*` | 输入 Q31 矩阵（M×N） |
| `pDst` | out | `arm_matrix_instance_q31*` | 输出 Q31 矩阵（N×M） |

#### 返回值

`ARM_MATH_SUCCESS` 或 `ARM_MATH_SIZE_MISMATCH`。

#### 示例代码

```c
#include "arm_math.h"

q31_t src_data[4] = {0x40000000, 0x20000000,  /* 0.5, 0.25 */
                     0x10000000, 0x30000000};  /* 0.125, 0.375 */
q31_t dst_data[4];

arm_matrix_instance_q31 matSrc = {2, 2, src_data};
arm_matrix_instance_q31 matDst = {2, 2, dst_data};

arm_mat_trans_q31(&matSrc, &matDst);
// dst_data = {0x40000000, 0x10000000,
//              0x20000000, 0x30000000}
```

---

### arm_mat_trans_q15

Q15 定点矩阵转置。

#### 原型

```c
arm_status arm_mat_trans_q15(
    const arm_matrix_instance_q15 *pSrc,
    arm_matrix_instance_q15 *pDst);
```

#### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrc` | in | `const arm_matrix_instance_q15*` | 输入 Q15 矩阵（M×N） |
| `pDst` | out | `arm_matrix_instance_q15*` | 输出 Q15 矩阵（N×M） |

#### 返回值

`ARM_MATH_SUCCESS` 或 `ARM_MATH_SIZE_MISMATCH`。

#### 示例代码

```c
#include "arm_math.h"

q15_t src_data[4] = {0x4000, 0x2000, 0x1000, 0x3000};
q15_t dst_data[4];

arm_matrix_instance_q15 matSrc = {2, 2, src_data};
arm_matrix_instance_q15 matDst = {2, 2, dst_data};

arm_mat_trans_q15(&matSrc, &matDst);
// dst_data = {0x4000, 0x1000, 0x2000, 0x3000}
```

---

## 7. 矩阵缩放

### arm_mat_scale_f32

浮点矩阵缩放：`pDst[i][j] = pSrc[i][j] * scale`。

#### 原型

```c
arm_status arm_mat_scale_f32(
    const arm_matrix_instance_f32 *pSrc,
    float32_t scale,
    arm_matrix_instance_f32 *pDst);
```

#### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrc` | in | `const arm_matrix_instance_f32*` | 输入矩阵 |
| `scale` | in | `float32_t` | 浮点缩放因子 |
| `pDst` | out | `arm_matrix_instance_f32*` | 输出矩阵 |

#### 返回值

`ARM_MATH_SUCCESS` 或 `ARM_MATH_SIZE_MISMATCH`。

#### 示例代码

```c
#include "arm_math.h"

float32_t src_data[4] = {1.0f, 2.0f, 3.0f, 4.0f};
float32_t dst_data[4];

arm_matrix_instance_f32 matSrc = {2, 2, src_data};
arm_matrix_instance_f32 matDst = {2, 2, dst_data};

arm_mat_scale_f32(&matSrc, 2.5f, &matDst);
// dst_data = {2.5, 5.0, 7.5, 10.0}
```

#### 注意事项

浮点缩放无溢出问题，可原地运算。

---

### arm_mat_scale_q31

Q31 定点矩阵缩放：`pDst[i][j] = (pSrc[i][j] * scaleFract) << shift`。

实际缩放因子 = `scaleFract * 2^(-shift)`。

#### 原型

```c
arm_status arm_mat_scale_q31(
    const arm_matrix_instance_q31 *pSrc,
    q31_t scaleFract,
    int32_t shift,
    arm_matrix_instance_q31 *pDst);
```

#### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrc` | in | `const arm_matrix_instance_q31*` | 输入 Q31 矩阵 |
| `scaleFract` | in | `q31_t` | 缩放因子分数部分（Q31 格式） |
| `shift` | in | `int32_t` | 移位位数（正=右移，负=左移） |
| `pDst` | out | `arm_matrix_instance_q31*` | 输出 Q31 矩阵 |

#### 返回值

`ARM_MATH_SUCCESS` 或 `ARM_MATH_SIZE_MISMATCH`。

#### 示例代码

```c
#include "arm_math.h"

/* 将矩阵每个元素乘以 0.75 */
q31_t src_data[4] = {0x40000000, 0x20000000, 0x10000000, 0x30000000};
q31_t dst_data[4];

arm_matrix_instance_q31 matSrc = {2, 2, src_data};
arm_matrix_instance_q31 matDst = {2, 2, dst_data};

arm_mat_scale_q31(&matSrc, 0x60000000, 0, &matDst);
// 缩放因子 = 0x60000000 * 2^0 = 0.75
// dst_data[0] = 0x40000000 * 0.75 = 0x30000000
```

#### 注意事项

`scaleFract` 和 `shift` 配合使用。`shift = 0` 做直接 Q31 乘法；`shift > 0` 乘法后右移（缩小）；`shift < 0` 乘法后左移（放大）。结果饱和处理。

---

### arm_mat_scale_q15

Q15 定点矩阵缩放。

#### 原型

```c
arm_status arm_mat_scale_q15(
    const arm_matrix_instance_q15 *pSrc,
    q15_t scaleFract,
    int32_t shift,
    arm_matrix_instance_q15 *pDst);
```

#### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrc` | in | `const arm_matrix_instance_q15*` | 输入 Q15 矩阵 |
| `scaleFract` | in | `q15_t` | 缩放因子分数部分（Q15 格式） |
| `shift` | in | `int32_t` | 移位位数 |
| `pDst` | out | `arm_matrix_instance_q15*` | 输出 Q15 矩阵 |

#### 返回值

`ARM_MATH_SUCCESS` 或 `ARM_MATH_SIZE_MISMATCH`。

#### 示例代码

```c
#include "arm_math.h"

/* 将矩阵每个元素乘以 0.5 */
q15_t src_data[4] = {0x4000, 0x2000, 0x1000, 0x3000};
q15_t dst_data[4];

arm_matrix_instance_q15 matSrc = {2, 2, src_data};
arm_matrix_instance_q15 matDst = {2, 2, dst_data};

arm_mat_scale_q15(&matSrc, 0x4000, 0, &matDst);
// 缩放因子 = 0x4000 * 2^0 = 0.5
// dst_data[0] = 0x4000 * 0.5 = 0x2000
```

---

## 8. 复数矩阵乘法

### arm_mat_cmplx_mult_f32

浮点复数矩阵乘法。

矩阵元素为复数，以**实部+虚部交错**方式存储：`{Re[0], Im[0], Re[1], Im[1], ...}`。

对于 A(M×K) \* B(K×N) = C(M×N)，内部数据数组长度为：
- A: `M * K * 2`（每个元素两个值：实部+虚部）
- B: `K * N * 2`
- C: `M * N * 2`

#### 原型

```c
arm_status arm_mat_cmplx_mult_f32(
    const arm_matrix_instance_f32 *pSrcA,
    const arm_matrix_instance_f32 *pSrcB,
    arm_matrix_instance_f32 *pDst);
```

#### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrcA` | in | `const arm_matrix_instance_f32*` | 输入复数矩阵 A（M×K） |
| `pSrcB` | in | `const arm_matrix_instance_f32*` | 输入复数矩阵 B（K×N） |
| `pDst` | out | `arm_matrix_instance_f32*` | 输出复数矩阵（M×N） |

#### 返回值

`ARM_MATH_SUCCESS` 或 `ARM_MATH_SIZE_MISMATCH`。

#### 示例代码

```c
#include "arm_math.h"

/* 复数矩阵 A (2×2): 每两个数为一组 (Re, Im)
 * | 1+2j   3+4j |
 * | 5+6j   7+8j |
 */
float32_t a_data[8] = {1,2, 3,4, 5,6, 7,8};

/* 复数矩阵 B (2×2) */
float32_t b_data[8] = {9,10, 11,12, 13,14, 15,16};

float32_t dst_data[8];  /* 2×2 复数矩阵: 2*2*2 = 8 个元素 */

arm_matrix_instance_f32 matA = {2, 2, a_data};
arm_matrix_instance_f32 matB = {2, 2, b_data};
arm_matrix_instance_f32 matDst = {2, 2, dst_data};

arm_mat_cmplx_mult_f32(&matA, &matB, &matDst);
// C[0][0] = (1+2j)*(9+10j) + (3+4j)*(13+14j)
//         = (1*9-2*10) + (1*10+2*9)j + (3*13-4*14) + (3*14+4*13)j
//         = -11 + 28j + (-17 + 94)j??  等等，手动算一下:
// (1+2j)(9+10j) = 9 + 10j + 18j + 20j² = 9 - 20 + 28j = -11 + 28j
// (3+4j)(13+14j) = 39 + 42j + 52j + 56j² = 39 - 56 + 94j = -17 + 94j
// 和 = (-11-17) + (28+94)j = -28 + 122j
// 所以 dst_data[0] = -28, dst_data[1] = 122
```

#### 注意事项

- `numRows` 和 `numCols` 表示矩阵的**行数和列数**，而**不是**数据数组的元素个数
- 数据数组长度应为 `numRows * numCols * 2`
- 复数的复数乘法公式：`(a+bj)(c+dj) = (ac-bd) + (ad+bc)j`

---

### arm_mat_cmplx_mult_q31

Q31 定点复数矩阵乘法。

#### 原型

```c
arm_status arm_mat_cmplx_mult_q31(
    const arm_matrix_instance_q31 *pSrcA,
    const arm_matrix_instance_q31 *pSrcB,
    arm_matrix_instance_q31 *pDst);
```

#### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrcA` | in | `const arm_matrix_instance_q31*` | 输入 Q31 复数矩阵 A |
| `pSrcB` | in | `const arm_matrix_instance_q31*` | 输入 Q31 复数矩阵 B |
| `pDst` | out | `arm_matrix_instance_q31*` | 输出 Q31 复数矩阵 |

#### 返回值

`ARM_MATH_SUCCESS` 或 `ARM_MATH_SIZE_MISMATCH`。

#### 示例代码

```c
#include "arm_math.h"

/* Q31 复数矩阵 A (2×2) */
q31_t a_data[8] = {0x40000000, 0x20000000,  /* 0.5+0.25j */
                   0x30000000, 0x10000000,  /* 0.375+0.125j */
                   0x20000000, 0x40000000,  /* 0.25+0.5j */
                   0x10000000, 0x30000000}; /* 0.125+0.375j */
q31_t b_data[8] = {0x10000000, 0x20000000,
                   0x30000000, 0x40000000,
                   0x40000000, 0x10000000,
                   0x20000000, 0x30000000};
q31_t dst_data[8];

arm_matrix_instance_q31 matA = {2, 2, a_data};
arm_matrix_instance_q31 matB = {2, 2, b_data};
arm_matrix_instance_q31 matDst = {2, 2, dst_data};

arm_mat_cmplx_mult_q31(&matA, &matB, &matDst);
```

#### 注意事项

Q31 复数乘法使用 64 位中间累加，结果饱和到 Q31 格式。

---

### arm_mat_cmplx_mult_q15

Q15 定点复数矩阵乘法。

#### 原型

```c
arm_status arm_mat_cmplx_mult_q15(
    const arm_matrix_instance_q15 *pSrcA,
    const arm_matrix_instance_q15 *pSrcB,
    arm_matrix_instance_q15 *pDst,
    q15_t *pScratch);
```

#### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrcA` | in | `const arm_matrix_instance_q15*` | 输入 Q15 复数矩阵 A |
| `pSrcB` | in | `const arm_matrix_instance_q15*` | 输入 Q15 复数矩阵 B |
| `pDst` | out | `arm_matrix_instance_q15*` | 输出 Q15 复数矩阵 |
| `pScratch` | in | `q15_t*` | 临时缓冲区，大小至少为 `2*K*N` 个 q15_t |

#### 返回值

`ARM_MATH_SUCCESS` 或 `ARM_MATH_SIZE_MISMATCH`。

#### 示例代码

```c
#include "arm_math.h"

q15_t a_data[8] = {0x4000, 0x2000, 0x3000, 0x1000,
                   0x2000, 0x4000, 0x1000, 0x3000};
q15_t b_data[8] = {0x1000, 0x2000, 0x3000, 0x4000,
                   0x4000, 0x1000, 0x2000, 0x3000};
q15_t dst_data[8];
q15_t scratch[8];  /* 2*K*N = 2*2*2 = 8 */

arm_matrix_instance_q15 matA = {2, 2, a_data};
arm_matrix_instance_q15 matB = {2, 2, b_data};
arm_matrix_instance_q15 matDst = {2, 2, dst_data};

arm_mat_cmplx_mult_q15(&matA, &matB, &matDst, scratch);
```

#### 注意事项

`pScratch` 的大小至少为 `2 * K * N` 个 q15_t 元素，其中 K 是 A 的列数，N 是 B 的列数。

---

## 9. 矩阵求逆

### arm_mat_inverse_f32

浮点矩阵求逆。使用**高斯-约当消元法**（Gauss-Jordan elimination）计算方阵的逆矩阵。

#### 原型

```c
arm_status arm_mat_inverse_f32(
    const arm_matrix_instance_f32 *src,
    arm_matrix_instance_f32 *dst);
```

#### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `src` | in | `const arm_matrix_instance_f32*` | 输入方阵 |
| `dst` | out | `arm_matrix_instance_f32*` | 输出逆矩阵 |

#### 返回值

| 返回值 | 说明 |
|--------|------|
| `ARM_MATH_SUCCESS` | 求逆成功 |
| `ARM_MATH_SIZE_MISMATCH` | 矩阵不是方阵（行列数不等） |
| `ARM_MATH_SINGULAR` | 矩阵奇异（行列式为 0），不存在逆矩阵 |

#### 示例代码

```c
#include "arm_math.h"
#include <stdio.h>

/* 3×3 方阵 */
float32_t src_data[9] = {
    1.0f, 2.0f, 3.0f,
    0.0f, 1.0f, 4.0f,
    5.0f, 6.0f, 0.0f
};
float32_t dst_data[9];
float32_t check_data[9];  /* 用于验证 A * A^(-1) = I */

arm_matrix_instance_f32 matSrc  = {3, 3, src_data};
arm_matrix_instance_f32 matDst  = {3, 3, dst_data};
arm_matrix_instance_f32 matCheck = {3, 3, check_data};

arm_status status = arm_mat_inverse_f32(&matSrc, &matDst);

if (status == ARM_MATH_SUCCESS) {
    /* 验证: A * A^(-1) 应等于单位矩阵 */
    arm_mat_mult_f32(&matSrc, &matDst, &matCheck);

    /* 打印结果 */
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            printf("%7.3f ", check_data[i * 3 + j]);
        }
        printf("\n");
    }
    /* 理想输出:
     *   1.000   0.000   0.000
     *   0.000   1.000   0.000
     *   0.000   0.000   1.000
     */
} else if (status == ARM_MATH_SINGULAR) {
    printf("矩阵奇异，无法求逆\n");
} else {
    printf("尺寸错误（仅支持方阵）\n");
}
```

#### 注意事项

- **仅 f32 和 f64 版本可用**，没有定点数（q31/q15）求逆函数
- 仅支持**方阵**（行数 = 列数）
- 大矩阵求逆计算量以 O(n³) 增长，建议不超过 **10×10**；更大矩阵建议使用专门的线性代数库
- 输入矩阵必须是满秩的（行列式 ≠ 0），否则返回 `ARM_MATH_SINGULAR`
- 对浮点精度敏感，接近奇异的矩阵（病态矩阵）可能产生较大误差

---

### arm_mat_inverse_f64

双精度浮点矩阵求逆。使用高斯-约当消元法，精度高于 f32 版本。

#### 原型

```c
arm_status arm_mat_inverse_f64(
    const arm_matrix_instance_f64 *src,
    arm_matrix_instance_f64 *dst);
```

#### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `src` | in | `const arm_matrix_instance_f64*` | 输入双精度方阵 |
| `dst` | out | `arm_matrix_instance_f64*` | 输出双精度逆矩阵 |

#### 返回值

`ARM_MATH_SUCCESS`、`ARM_MATH_SIZE_MISMATCH` 或 `ARM_MATH_SINGULAR`。

#### 示例代码

```c
#include "arm_math.h"

/* 2×2 双精度矩阵求逆 */
float64_t src_data[4] = {4.0, 7.0, 2.0, 6.0};
float64_t dst_data[4];

arm_matrix_instance_f64 matSrc = {2, 2, src_data};
arm_matrix_instance_f64 matDst = {2, 2, dst_data};

arm_status status = arm_mat_inverse_f64(&matSrc, &matDst);

if (status == ARM_MATH_SUCCESS) {
    /* 逆矩阵应为:
     *       | 0.6  -0.7 |
     *  A⁻¹ = | -0.2  0.4 |
     * 验证: 4*0.6 + 7*(-0.2) = 2.4 - 1.4 = 1.0
     *       4*(-0.7) + 7*0.4 = -2.8 + 2.8 = 0.0
     *       2*0.6 + 6*(-0.2) = 1.2 - 1.2 = 0.0
     *       2*(-0.7) + 6*0.4 = -1.4 + 2.4 = 1.0
     */
}
```

#### 注意事项

f64 版本提供更高精度，适合对精度要求高的计算，但相比 f32 版本占用更多内存且运算更慢。GD32F303 为 Cortex-M4F，硬件仅支持单精度浮点，f64 运算由软件模拟实现。

---

## 数据类型选型建议

| 场景 | 推荐类型 | 原因 |
|------|---------|------|
| 有 FPU 的 MCU（GD32F303） | `f32` | 硬件浮点加速，无溢出问题 |
| 高精度定点矩阵运算 | `q31` | 32 位精度，适合滤波/控制 |
| 存储/带宽受限 | `q15` | 内存减半，可成对处理 |
| 双精度求逆 | `f64` | 更高数值精度（软件模拟） |

> **注意**：定点数版本（q31/q15）的加法和乘法结果经过饱和处理。矩阵尺寸不匹配时所有函数均返回 `ARM_MATH_SIZE_MISMATCH`。
