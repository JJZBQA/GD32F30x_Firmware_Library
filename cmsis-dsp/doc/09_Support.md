# CMSIS-DSP 支持函数 (Support Functions)

## 概述

支持函数提供通用的向量操作工具，包括**向量拷贝**、**向量填充**、**数据类型转换**以及**环形缓冲区辅助操作**。这些函数不涉及复杂的数学运算，而是为上层信号处理流程提供数据搬移、格式转换和缓冲管理的基础能力。

所有函数的命名遵循 `arm_<操作>_<数据类型>` 的约定，数据类型后缀包括 `f32`（单精度浮点）、`q31`（Q31 定点）、`q15`（Q15 定点）和 `q7`（Q7 定点）。

---

## 1. arm_copy — 向量拷贝

`pDst[n] = pSrc[n]`，将源向量的元素逐字节/逐元素复制到目标向量。

### 原型

```c
void arm_copy_f32(const float32_t *pSrc, float32_t *pDst, uint32_t blockSize);
void arm_copy_q31(const q31_t *pSrc, q31_t *pDst, uint32_t blockSize);
void arm_copy_q15(const q15_t *pSrc, q15_t *pDst, uint32_t blockSize);
void arm_copy_q7 (const q7_t  *pSrc, q7_t  *pDst, uint32_t blockSize);
```

### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrc` | in | `const float32_t/q31_t/q15_t/q7_t*` | 输入源向量指针 |
| `pDst` | out | `float32_t/q31_t/q15_t/q7_t*` | 输出目标向量指针 |
| `blockSize` | in | `uint32_t` | 向量长度（元素个数） |

### 返回值

无

### 示例代码

```c
#include "arm_math.h"

float32_t src[4] = {1.0f, 2.0f, 3.0f, 4.0f};
float32_t dst[4];

arm_copy_f32(src, dst, 4);
// dst = {1.0f, 2.0f, 3.0f, 4.0f}
```

### 注意事项

- 使用 CMSIS-DSP 的循环展开优化，对于**短向量**（几十到几百个元素）性能优于 `memcpy`。
- `pSrc` 和 `pDst` 不允许重叠（不像 `memmove` 处理重叠拷贝）。
- `q7` 版本按字节拷贝，适合原始传感器数据或 8 位音频样本的搬移。

---

## 2. arm_fill — 向量填充

用同一个常量值填充整个目标数组。

### 原型

```c
void arm_fill_f32(float32_t value, float32_t *pDst, uint32_t blockSize);
void arm_fill_q31(q31_t     value, q31_t     *pDst, uint32_t blockSize);
void arm_fill_q15(q15_t     value, q15_t     *pDst, uint32_t blockSize);
void arm_fill_q7 (q7_t      value, q7_t      *pDst, uint32_t blockSize);
```

### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `value` | in | `float32_t/q31_t/q15_t/q7_t` | 填充用的常量值 |
| `pDst` | out | `float32_t/q31_t/q15_t/q7_t*` | 输出目标向量指针 |
| `blockSize` | in | `uint32_t` | 向量长度 |

### 返回值

无

### 示例代码

```c
#include "arm_math.h"

float32_t buf[4];

arm_fill_f32(0.0f, buf, 4);
// buf = {0.0f, 0.0f, 0.0f, 0.0f}

arm_fill_f32(1.0f, buf, 3);
// buf = {1.0f, 1.0f, 1.0f, 0.0f}  (只填充前 3 个元素)
```

### 注意事项

- 常用于初始化缓冲区或将数组置零。
- 定点版本直接填充原始整数值（不是 Q 格式转换后的值）。例如 `arm_fill_q15(0x4000, buf, 4)` 填充 Q15 表示的 0.5。

---

## 3. 类型转换函数

提供 12 个函数，在浮点（`f32`）与 Q 格式定点数（`q31`/`q15`/`q7`）之间互相转换。

### 函数总览

| 函数 | 方向 | 说明 |
|------|------|------|
| `arm_float_to_q31` | f32 → q31 | float [-1,+1] → Q31 [-2^31, 2^31-1] |
| `arm_float_to_q15` | f32 → q15 | float [-1,+1] → Q15 [-32768, 32767] |
| `arm_float_to_q7` | f32 → q7 | float [-1,+1] → Q7 [-128, 127] |
| `arm_q31_to_float` | q31 → f32 | 反向转换 |
| `arm_q31_to_q15` | q31 → q15 | Q31 截断到 Q15（右移 16 位，饱和处理） |
| `arm_q31_to_q7` | q31 → q7 | Q31 截断到 Q7（右移 24 位，饱和处理） |
| `arm_q15_to_float` | q15 → f32 | Q15 转浮点 |
| `arm_q15_to_q31` | q15 → q31 | Q15 扩展到 Q31（左移 16 位） |
| `arm_q15_to_q7` | q15 → q7 | Q15 截断到 Q7 |
| `arm_q7_to_float` | q7 → f32 | Q7 转浮点 |
| `arm_q7_to_q31` | q7 → q31 | Q7 扩展到 Q31 |
| `arm_q7_to_q15` | q7 → q15 | Q7 扩展到 Q15 |

### 通用原型模式

所有转换函数均遵循统一参数模式：

```c
void arm_<src>_to_<dst>(
    const <src_type> *pSrc,
    <dst_type> *pDst,
    uint32_t blockSize);
```

### 参数表格（通用）

| 参数 | 方向 | 说明 |
|------|------|------|
| `pSrc` | in | 输入向量指针 |
| `pDst` | out | 输出向量指针 |
| `blockSize` | in | 向量长度 |

### 3.1 arm_float_to_q31 — f32 → q31

将 `[-1.0, +1.0]` 范围内的浮点数转换为 Q31 定点数。浮点值 1.0 对应 `0x7FFFFFFF`，-1.0 对应 `0x80000000`。

```c
#include "arm_math.h"

float32_t src[4] = {0.5f, -0.25f, 1.0f, -1.0f};
q31_t dst[4];

arm_float_to_q31(src, dst, 4);
// dst[0] = 0x40000000   (0.5)
// dst[1] = 0xE0000000   (-0.25)
// dst[2] = 0x7FFFFFFF   (1.0，饱和)
// dst[3] = 0x80000000   (-1.0)
```

### 3.2 arm_float_to_q15 — f32 → q15

```c
float32_t src[4] = {0.5f, -0.25f, 1.0f, -1.0f};
q15_t dst[4];

arm_float_to_q15(src, dst, 4);
// dst[0] = 0x4000   (0.5)
// dst[1] = 0xE000   (-0.25)
// dst[2] = 0x7FFF   (1.0，饱和)
// dst[3] = 0x8000   (-1.0)
```

### 3.3 arm_float_to_q7 — f32 → q7

```c
float32_t src[4] = {0.5f, -0.25f, 1.0f, -1.0f};
q7_t dst[4];

arm_float_to_q7(src, dst, 4);
// dst[0] = 0x40   (0.5)
// dst[1] = 0xE0   (-0.25)
// dst[2] = 0x7F   (1.0，饱和)
// dst[3] = 0x80   (-1.0)
```

### 3.4 arm_q31_to_float — q31 → f32

```c
q31_t src[4] = {0x40000000, 0xE0000000, 0x7FFFFFFF, 0x80000000};
float32_t dst[4];

arm_q31_to_float(src, dst, 4);
// dst[0] = 0.5f
// dst[1] = -0.25f
// dst[2] = 1.0f
// dst[3] = -1.0f
```

### 3.5 arm_q31_to_q15 — q31 → q15

Q31 右移 16 位截断到 Q15，结果饱和处理。

```c
q31_t src[4] = {0x40000000, 0xE0000000, 0x7FFFFFFF, 0x80000000};
q15_t dst[4];

arm_q31_to_q15(src, dst, 4);
// dst[0] = 0x4000
// dst[1] = 0xE000
// dst[2] = 0x7FFF   (0x7FFFFFFF >> 16 = 0x7FFF)
// dst[3] = 0x8000
```

### 3.6 arm_q31_to_q7 — q31 → q7

Q31 右移 24 位截断到 Q7，结果饱和处理。

```c
q31_t src[4] = {0x40000000, 0xE0000000, 0x7FFFFFFF, 0x80000000};
q7_t dst[4];

arm_q31_to_q7(src, dst, 4);
// dst[0] = 0x40
// dst[1] = 0xE0
// dst[2] = 0x7F
// dst[3] = 0x80
```

### 3.7 arm_q15_to_float — q15 → f32

```c
q15_t src[4] = {0x4000, 0xE000, 0x7FFF, 0x8000};
float32_t dst[4];

arm_q15_to_float(src, dst, 4);
// dst[0] = 0.5f
// dst[1] = -0.25f
// dst[2] = 0.99997f  (接近 1.0)
// dst[3] = -1.0f
```

### 3.8 arm_q15_to_q31 — q15 → q31

Q15 左移 16 位扩展到 Q31（低位补零）。

```c
q15_t src[4] = {0x4000, 0xE000, 0x7FFF, 0x8000};
q31_t dst[4];

arm_q15_to_q31(src, dst, 4);
// dst[0] = 0x40000000
// dst[1] = 0xE0000000
// dst[2] = 0x7FFF0000
// dst[3] = 0x80000000
```

### 3.9 arm_q15_to_q7 — q15 → q7

Q15 截断低 8 位（右移 8 位）到 Q7。

```c
q15_t src[4] = {0x4000, 0xE000, 0x7FFF, 0x8000};
q7_t dst[4];

arm_q15_to_q7(src, dst, 4);
// dst[0] = 0x40
// dst[1] = 0xE0
// dst[2] = 0x7F
// dst[3] = 0x80
```

### 3.10 arm_q7_to_float — q7 → f32

```c
q7_t src[4] = {0x40, 0xE0, 0x7F, 0x80};
float32_t dst[4];

arm_q7_to_float(src, dst, 4);
// dst[0] = 0.5f
// dst[1] = -0.25f
// dst[2] = 0.992f  (127/128)
// dst[3] = -1.0f
```

### 3.11 arm_q7_to_q31 — q7 → q31

Q7 左移 24 位扩展到 Q31。

```c
q7_t src[4] = {0x40, 0xE0, 0x7F, 0x80};
q31_t dst[4];

arm_q7_to_q31(src, dst, 4);
// dst[0] = 0x40000000
// dst[1] = 0xE0000000
// dst[2] = 0x7F000000
// dst[3] = 0x80000000
```

### 3.12 arm_q7_to_q15 — q7 → q15

Q7 左移 8 位扩展到 Q15。

```c
q7_t src[4] = {0x40, 0xE0, 0x7F, 0x80};
q15_t dst[4];

arm_q7_to_q15(src, dst, 4);
// dst[0] = 0x4000
// dst[1] = 0xE000
// dst[2] = 0x7F00
// dst[3] = 0x8000
```

---

## 4. 环形缓冲辅助函数

环形缓冲区（Circular Buffer）是一种固定大小的 FIFO 数据结构，写指针到达末尾后自动回绕到头部，适合数据流处理场景（如 ADC 采样、音频流、串口接收）。

CMSIS-DSP 提供 6 个内联辅助函数用于环形缓冲区的读写操作：

| 函数 | 数据类型 | 操作 |
|------|---------|------|
| `arm_circularWrite_f32` | float32（用 `int32_t` 索引） | 写入环形缓冲区 |
| `arm_circularRead_f32` | float32 | 从环形缓冲区读取 |
| `arm_circularWrite_q15` | q15 | 写入环形缓冲区 |
| `arm_circularRead_q15` | q15 | 从环形缓冲区读取 |
| `arm_circularWrite_q7` | q7 | 写入环形缓冲区 |
| `arm_circularRead_q7` | q7 | 从环形缓冲区读取 |

> **注意**：这些函数以 `__STATIC_FORCEINLINE` 内联方式实现，编译后无函数调用开销，但使用前需确认缓冲区已正确初始化。

### 4.1 arm_circularWrite_f32

### 原型

```c
__STATIC_FORCEINLINE void arm_circularWrite_f32(
    int32_t *circBuffer,
    int32_t L,
    uint16_t *writeOffset,
    int32_t bufferInc,
    const int32_t *src,
    int32_t srcInc,
    uint32_t blockSize);
```

### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `circBuffer` | in/out | `int32_t*` | 环形缓冲区基址（实际存储 float32 数据） |
| `L` | in | `int32_t` | 缓冲区长度（元素个数） |
| `writeOffset` | in/out | `uint16_t*` | 当前写偏移，函数内部自动更新 |
| `bufferInc` | in | `int32_t` | 每次写入后偏移增量（通常为 1） |
| `src` | in | `const int32_t*` | 源数据指针 |
| `srcInc` | in | `int32_t` | 源数据步进（通常为 1） |
| `blockSize` | in | `uint32_t` | 待写入的元素个数 |

### 返回值

无

### 示例代码

```c
#include "arm_math.h"

#define BUF_LEN 16

float32_t circ_buf[BUF_LEN];  // 环形缓冲区
uint16_t write_idx = 0;       // 写指针
float32_t input[4] = {1.0f, 2.0f, 3.0f, 4.0f};

// 写入 4 个元素
arm_circularWrite_f32(
    (int32_t*)circ_buf, BUF_LEN, &write_idx, 1,
    (int32_t*)input, 1, 4);
// 写入后 write_idx = 4，circ_buf[0..3] = {1.0f, 2.0f, 3.0f, 4.0f}

// 再次写入 4 个元素（从 write_idx=4 开始写入）
arm_circularWrite_f32(
    (int32_t*)circ_buf, BUF_LEN, &write_idx, 1,
    (int32_t*)input, 1, 4);
// 写入后 write_idx = 8
```

### 4.2 arm_circularRead_f32

### 原型

```c
__STATIC_FORCEINLINE void arm_circularRead_f32(
    int32_t *circBuffer,
    int32_t L,
    int32_t *readOffset,
    int32_t bufferInc,
    int32_t *dst,
    int32_t *dst_base,
    int32_t dst_length,
    int32_t dstInc,
    uint32_t blockSize);
```

### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `circBuffer` | in | `int32_t*` | 环形缓冲区基址 |
| `L` | in | `int32_t` | 缓冲区长度 |
| `readOffset` | in/out | `int32_t*` | 当前读偏移，函数内部自动更新 |
| `bufferInc` | in | `int32_t` | 读取后偏移增量（通常为 1） |
| `dst` | in/out | `int32_t*` | 目标缓冲区当前写位置指针 |
| `dst_base` | in | `int32_t*` | 目标缓冲区基址 |
| `dst_length` | in | `int32_t` | 目标缓冲区长度 |
| `dstInc` | in | `int32_t` | 目标缓冲区写步进（通常为 1） |
| `blockSize` | in | `uint32_t` | 待读取的元素个数 |

### 返回值

无

### 示例代码

```c
#include "arm_math.h"

#define BUF_LEN 16

float32_t circ_buf[BUF_LEN];  // 已填充数据的环形缓冲区
int32_t read_idx = 0;          // 读指针
float32_t output[8];           // 输出缓冲区

// 从环形缓冲区读取 4 个元素到 output
arm_circularRead_f32(
    (int32_t*)circ_buf, BUF_LEN, &read_idx, 1,
    (int32_t*)output, (int32_t*)output, 8, 1, 4);
// 读取后 read_idx = 4，output[0..3] = circ_buf[0..3]
```

### 4.3 arm_circularWrite_q15 / arm_circularRead_q15

与 f32 版本类似，但数据类型为 `q15_t`，缓冲区基址和源/目标均为 `q15_t*`。

```c
#include "arm_math.h"

#define BUF_LEN 32

q15_t circ_buf[BUF_LEN];
uint16_t write_idx = 0;
q15_t input[8] = {0x1000, 0x2000, 0x3000, 0x4000,
                  0x5000, 0x6000, 0x7000, 0x8000};

arm_circularWrite_q15(circ_buf, BUF_LEN, &write_idx, 1,
                      input, 1, 8);

int32_t read_idx = 0;
q15_t output[8];

arm_circularRead_q15(circ_buf, BUF_LEN, &read_idx, 1,
                     output, output, 8, 1, 8);
```

### 4.4 arm_circularWrite_q7 / arm_circularRead_q7

数据类型为 `q7_t`，适用于 8 位数据流（如原始传感器字节）。

```c
#include "arm_math.h"

#define BUF_LEN 64

q7_t circ_buf[BUF_LEN];
uint16_t write_idx = 0;
q7_t input[16] = {0};

// 初始化输入数据
for (int i = 0; i < 16; i++) input[i] = (q7_t)(i * 8);

arm_circularWrite_q7(circ_buf, BUF_LEN, &write_idx, 1,
                     input, 1, 16);

int32_t read_idx = 0;
q7_t output[16];

arm_circularRead_q7(circ_buf, BUF_LEN, &read_idx, 1,
                    output, output, 16, 1, 16);
```

### 环形缓冲区使用要点

- **缓冲区长度 L 必须大于单次读/写的 blockSize**，否则会覆盖尚未读取的数据。
- `writeOffset` / `readOffset` 在每次调用后会自动更新，应用程序只需在初始化时置零。
- `bufferInc` 通常为 1（顺序读/写），但也可以设为其他值实现跳步采样。
- `srcInc` 和 `dstInc` 控制源/目标缓冲区的步进，设为 1 表示连续存取。
- `arm_circularRead_f32` 的 `dst` 和 `dst_base` 配合可实现目标缓冲区的自动回绕（但通常目标缓冲区为线性数组，`dst_base = dst` 且 `dst_length` 足够大即可避免回绕）。
- 这些函数不包含互斥锁，在多中断/多任务环境中使用时需自行保证临界区保护。
