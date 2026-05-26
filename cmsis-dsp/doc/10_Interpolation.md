# 插值函数 (Interpolation Functions)

**分类编号**: `10_Interpolation.md`  
**函数数量**: 8  
**头文件**: `arm_math.h`  
**链接库**: `arm_cortexM4lf_math.lib`

---

## 概述

Interpolation 类别提供一维线性插值和二维双线性插值功能，基于查找表（LUT）实现。适用于传感器校准、波形合成、图像缩放等需要从离散采样点重建连续信号的场景。

| 子功能 | 函数数 | 说明 |
|--------|--------|------|
| 线性插值 (Linear) | 4 | `arm_linear_interp_f32/q31/q15/q7` |
| 双线性插值 (Bilinear) | 4 | `arm_bilinear_interp_f32/q31/q15/q7` |

---

## 一维线性插值

### arm_linear_interp_f32 — 浮点线性插值

根据一维查找表对输入 `x` 进行线性插值。超出表范围时返回边界值（不报错）。

#### 实例结构体

```c
typedef struct
{
    uint32_t nValues;           /* 查找表条目数 */
    float32_t x1;               /* 第一个 x 值（最小值） */
    float32_t xSpacing;         /* x 的等间隔步长 */
    float32_t *pYData;          /* 指向 Y 值表的指针 */
} arm_linear_interp_instance_f32;
```

`xSpacing` 的计算方式：`xSpacing = (xMax - xMin) / (nValues - 1)`。其中 `xMin = x1`，`xMax = x1 + (nValues-1)*xSpacing`。

#### 原型

```c
float32_t arm_linear_interp_f32(
    arm_linear_interp_instance_f32 *S,
    float32_t x);
```

#### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `S` | in/out | `arm_linear_interp_instance_f32*` | 指向已初始化实例的指针 |
| `x` | in | `float32_t` | 输入值 |

#### 返回值

| 条件 | 返回值 |
|------|--------|
| `x < xMin` | `pYData[0]`（下边界值） |
| `x > xMax` | `pYData[nValues-1]`（上边界值） |
| `xMin ≤ x ≤ xMax` | 线性插值结果 |

#### 示例代码

```c
#include "arm_math.h"

void linear_interp_f32_demo(void)
{
    arm_linear_interp_instance_f32 S;
    float32_t y;
    uint32_t i;

    /* 构建 y = x² 查找表，x 范围 [0, 10]，11 个点 */
    float32_t yTable[11];
    for (i = 0; i < 11; i++)
        yTable[i] = (float32_t)(i * i); // {0,1,4,9,...,100}

    S.nValues  = 11;
    S.x1       = 0.0f;
    S.xSpacing = 1.0f;   // (10-0)/(11-1) = 1.0
    S.pYData   = yTable;

    y = arm_linear_interp_f32(&S, 2.5f);   // ≈ 6.25
    y = arm_linear_interp_f32(&S, 5.0f);   // = 25.0（精确命中）
    y = arm_linear_interp_f32(&S, 10.5f);  // = 100.0（超出上界）
    y = arm_linear_interp_f32(&S, -1.0f);  // = 0.0（超出下界）
}
```

---

### arm_linear_interp_q31 — Q31 定点线性插值

输入 `x` 采用 **12.20 格式**：高 12 位为表索引，低 20 位为小数部分。最大支持 **4096** 条目（2¹²）。

**注意**：定点版本的接口与浮点版本不同，不使用结构体，而是直接传入 `pYData`、`x` 和 `nValues`。

#### 原型

```c
q31_t arm_linear_interp_q31(
    q31_t *pYData,
    q31_t x,
    uint32_t nValues);
```

#### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pYData` | in | `q31_t*` | Q31 格式的 Y 值查找表 |
| `x` | in | `q31_t` | 12.20 格式输入，高 12 位索引，低 20 位小数 |
| `nValues` | in | `uint32_t` | 查找表条目数 |

#### 返回值

| 条件 | 返回值 |
|------|--------|
| `x` 超出范围 | 边界 Y 值（Q31 格式） |
| 正常范围 | 线性插值结果（Q31 格式） |

#### 示例代码

```c
#include "arm_math.h"

void linear_interp_q31_demo(void)
{
    /* y = sin(x) 查表，32 点均匀采样 */
    q31_t yTable[32];
    uint32_t i;
    for (i = 0; i < 32; i++)
    {
        float32_t rad = 2.0f * 3.1415926f * i / 32.0f;
        yTable[i] = (q31_t)(arm_sin_f32(rad) * 2147483648.0f);
    }

    /* x 的 12.20 格式编码：
     * 索引 = (int)(x / xSpacing)，映射到 12 位整数部分
     * 例如：当 xSpacing = 1.0 时，x = 2.5 → 索引 2，小数 0.5
     * 12.20 编码值 = (2 << 20) | (int)(0.5 * 2^20) ≈ 0x00280000
     */
    q31_t x_12_20 = 0x00280000;       // 对应浮点 2.5
    q31_t y = arm_linear_interp_q31(yTable, x_12_20, 32);
}
```

---

### arm_linear_interp_q15 — Q15 定点线性插值

与 `arm_linear_interp_q31` 类似，但 Y 值表为 Q15 格式，返回 Q15 结果。

#### 原型

```c
q15_t arm_linear_interp_q15(
    q15_t *pYData,
    q31_t x,
    uint32_t nValues);
```

#### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pYData` | in | `q15_t*` | Q15 格式的 Y 值查找表 |
| `x` | in | `q31_t` | 12.20 格式输入 |
| `nValues` | in | `uint32_t` | 查找表条目数 |

#### 示例代码

```c
#include "arm_math.h"

void linear_interp_q15_demo(void)
{
    q15_t yTable[64];
    for (int i = 0; i < 64; i++)
        yTable[i] = (q15_t)((i * 512) - 16384);  // 示例数据

    q31_t x = (5 << 20) | (int)(0.75f * 1048576); // 索引 5，小数 0.75
    q15_t y = arm_linear_interp_q15(yTable, x, 64);
}
```

---

### arm_linear_interp_q7 — Q7 定点线性插值

Y 值表为 Q7 格式，返回 Q7 结果。精度最低但占用存储最小。

#### 原型

```c
q7_t arm_linear_interp_q7(
    q7_t *pYData,
    q31_t x,
    uint32_t nValues);
```

#### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pYData` | in | `q7_t*` | Q7 格式的 Y 值查找表 |
| `x` | in | `q31_t` | 12.20 格式输入 |
| `nValues` | in | `uint32_t` | 查找表条目数 |

#### 示例代码

```c
#include "arm_math.h"

void linear_interp_q7_demo(void)
{
    q7_t yTable[16] = {0, 16, 32, 48, 64, 80, 96, 112,
                       127, 112, 96, 80, 64, 48, 32, 16};
    q31_t x = (7 << 20);  // 精确索引 7
    q7_t y = arm_linear_interp_q7(yTable, x, 16);
}
```

---

## 二维双线性插值

### arm_bilinear_interp_f32 — 浮点双线性插值

对二维表格进行双线性插值。对输入 `(X, Y)` 取其整数部分作为索引，小数部分作为权重，对周围 4 个点进行加权平均。超出表格范围返回 0。

#### 实例结构体

```c
typedef struct
{
    uint16_t numRows;           /* 行数 */
    uint16_t numCols;           /* 列数 */
    float32_t *pData;           /* 指向二维表格的指针（行优先） */
} arm_bilinear_interp_instance_f32;
```

表格组织方式（行优先）：`pData[x + y * numCols]`，其中 `x ∈ [0, numRows-1]`，`y ∈ [0, numCols-1]`。

#### 原型

```c
float32_t arm_bilinear_interp_f32(
    const arm_bilinear_interp_instance_f32 *S,
    float32_t X,
    float32_t Y);
```

#### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `S` | in | `arm_bilinear_interp_instance_f32*` | 指向已初始化实例的指针 |
| `X` | in | `float32_t` | X 坐标（对应行索引） |
| `Y` | in | `float32_t` | Y 坐标（对应列索引） |

#### 返回值

| 条件 | 返回值 |
|------|--------|
| `X` 或 `Y` 超出 `[0, numRows-1]` / `[0, numCols-1]` | `0.0f` |
| 正常范围内 | 双线性插值结果 |

#### 插值公式

```
f(X, Y) = f(XF,   YF)   * (1-dx) * (1-dy)
        + f(XF+1, YF)   * dx     * (1-dy)
        + f(XF,   YF+1) * (1-dx) * dy
        + f(XF+1, YF+1) * dx     * dy
```
其中 `XF = floor(X)`，`YF = floor(Y)`，`dx = X - XF`，`dy = Y - YF`。

#### 示例代码

```c
#include "arm_math.h"

void bilinear_interp_f32_demo(void)
{
    arm_bilinear_interp_instance_f32 S;
    float32_t y;

    /* 构建 3×4 二维表格（行优先）：
     * 列:  0   1   2   3
     * 行0: 0   1   2   3
     * 行1: 10  11  12  13
     * 行2: 20  21  22  23
     */
    float32_t table[12] = {
        0,  1,  2,  3,
       10, 11, 12, 13,
       20, 21, 22, 23
    };

    S.numRows = 3;
    S.numCols = 4;
    S.pData   = table;

    /* 精确命中表格点 */
    y = arm_bilinear_interp_f32(&S, 1.0f, 2.0f);  // = 12.0

    /* 双线性插值 */
    y = arm_bilinear_interp_f32(&S, 1.5f, 1.5f);  // ≈ 11.0

    /* 超出范围返回 0 */
    y = arm_bilinear_interp_f32(&S, 5.0f, 5.0f);  // = 0.0f
}
```

---

### arm_bilinear_interp_q31 — Q31 定点双线性插值

使用 Q31 格式的二维查找表，`X` 和 `Y` 均为 12.20 格式。

#### 实例结构体

```c
typedef struct
{
    uint16_t numRows;
    uint16_t numCols;
    q31_t *pData;
} arm_bilinear_interp_instance_q31;
```

#### 原型

```c
q31_t arm_bilinear_interp_q31(
    arm_bilinear_interp_instance_q31 *S,
    q31_t X,
    q31_t Y);
```

#### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `S` | in/out | `arm_bilinear_interp_instance_q31*` | 指向实例的指针 |
| `X` | in | `q31_t` | 12.20 格式 X 坐标 |
| `Y` | in | `q31_t` | 12.20 格式 Y 坐标 |

#### 示例代码

```c
#include "arm_math.h"

void bilinear_interp_q31_demo(void)
{
    arm_bilinear_interp_instance_q31 S;
    q31_t table[6] = {
        0x00000000, 0x40000000,  // 行0: 0.0, 0.5
        0x7FFFFFFF, 0x40000000,  // 行1: 1.0, 0.5
        0x40000000, 0x00000000   // 行2: 0.5, 0.0
    };

    S.numRows = 3;
    S.numCols = 2;
    S.pData   = table;

    /* X=1.5, Y=0.5 → 12.20: X=0x00180000, Y=0x00080000 */
    q31_t y = arm_bilinear_interp_q31(&S, 0x00180000, 0x00080000);
}
```

---

### arm_bilinear_interp_q15 — Q15 定点双线性插值

#### 原型

```c
q15_t arm_bilinear_interp_q15(
    arm_bilinear_interp_instance_q15 *S,
    q31_t X,
    q31_t Y);
```

#### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `S` | in/out | `arm_bilinear_interp_instance_q15*` | 指向 Q15 实例的指针 |
| `X` | in | `q31_t` | 12.20 格式 X 坐标 |
| `Y` | in | `q31_t` | 12.20 格式 Y 坐标 |

#### 示例代码

```c
#include "arm_math.h"

void bilinear_interp_q15_demo(void)
{
    arm_bilinear_interp_instance_q15 S;
    q15_t table[4] = {0, 100, 200, 300};
    q31_t x, y;

    S.numRows = 2;
    S.numCols = 2;
    S.pData   = table;

    x = (1 << 20) | (int)(0.5f * 1048576);  // 1.5
    y = (1 << 20) | (int)(0.0f * 1048576);  // 1.0

    q15_t result = arm_bilinear_interp_q15(&S, x, y);
}
```

---

### arm_bilinear_interp_q7 — Q7 定点双线性插值

#### 原型

```c
q7_t arm_bilinear_interp_q7(
    arm_bilinear_interp_instance_q7 *S,
    q31_t X,
    q31_t Y);
```

#### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `S` | in/out | `arm_bilinear_interp_instance_q7*` | 指向 Q7 实例的指针 |
| `X` | in | `q31_t` | 12.20 格式 X 坐标 |
| `Y` | in | `q31_t` | 12.20 格式 Y 坐标 |

#### 示例代码

```c
#include "arm_math.h"

void bilinear_interp_q7_demo(void)
{
    arm_bilinear_interp_instance_q7 S;
    q7_t table[4] = {10, 20, 30, 40};

    S.numRows = 2;
    S.numCols = 2;
    S.pData   = table;

    q31_t x = 0x00180000;  // 1.5
    q31_t y = 0x00180000;  // 1.5
    q7_t result = arm_bilinear_interp_q7(&S, x, y);
}
```

---

## 选择指南

| 应用场景 | 推荐函数 | 原因 |
|----------|---------|------|
| 传感器校准（单变量） | `arm_linear_interp_f32` | 简单高效 |
| 图像缩放 / 二维校准 | `arm_bilinear_interp_f32` | 浮点，精度高 |
| 无 FPU 环境（一维） | `arm_linear_interp_q31/q15/q7` | 定点运算 |
| 存储受限（一维） | `arm_linear_interp_q7` | 每条目仅 1 字节 |
| 无 FPU 环境（二维） | `arm_bilinear_interp_q31/q15/q7` | 定点双线性 |

---

*文档版本: v1.0 — 对应 CMSIS-DSP V1.6.0*
