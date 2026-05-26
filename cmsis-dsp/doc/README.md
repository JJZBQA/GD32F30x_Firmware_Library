# CMSIS-DSP 库 API 参考手册

**版本**: CMSIS-DSP V1.6.0  
**目标平台**: ARM Cortex-M4F (GD32F303CBT6)  
**链接库**: `arm_cortexM4lf_math.lib`

## 概述

CMSIS-DSP 是 ARM 官方提供的数字信号处理库，为 Cortex-M 内核提供优化的 DSP 函数实现。本库利用 Cortex-M4F 的 **FPU**（浮点运算单元）和 **SIMD**（单指令多数据）指令，在 f32 类型上获得接近纯硬件实现的性能。

### 函数分类

| 分类 | 文件 | 函数数量 | 说明 |
|------|------|---------|------|
| Basic Math | `01_BasicMath.md` | 9 | 向量加减乘除、绝对值、取反、偏移、缩放、点积、移位 |
| Fast Math | `02_FastMath.md` | 8 | 正弦、余弦、平方根（标量和向量） |
| Complex Math | `03_ComplexMath.md` | 6 | 复数共轭、模值、模平方、点积、乘法 |
| Filtering | `04_Filtering.md` | 55 | FIR/IIR 滤波、LMS 自适应、卷积、相关、插值/抽取滤波 |
| Matrix | `05_Matrix.md` | 11 | 矩阵加减乘、转置、求逆、缩放、复数矩阵乘 |
| Transform | `06_Transform.md` | 36 | CFFT/RFFT/DCT4 变换（含新旧两套 API） |
| Controller | `07_Controller.md` | 19 | PID 控制器、Clarke/Park 变换、正余弦计算 |
| Statistics | `08_Statistics.md` | 7 | 均值、均方根、标准差、方差、功率、最小值、最大值 |
| Support | `09_Support.md` | 20 | 数据拷贝、填充、类型转换（float↔Q31/Q15/Q7） |
| Interpolation | `10_Interpolation.md` | 8 | 一维线性插值、二维双线性插值 |

## 数据类型说明

CMSIS-DSP 定义了 4 种数据类型，覆盖浮点和定点运算：

| 类型 | 定义 | 说明 |
|------|------|------|
| `float32_t` | `float` | 单精度浮点，Cortex-M4F 硬件原生支持，性能最优 |
| `q31_t` | `int32_t` | Q31 定点数，范围 [-1, +1)，32 位，1 位符号 + 31 位小数 |
| `q15_t` | `int16_t` | Q15 定点数，范围 [-1, +1)，16 位，1 位符号 + 15 位小数 |
| `q7_t` | `int8_t` | Q7 定点数，范围 [-1, +1)，8 位，1 位符号 + 7 位小数 |

### Q 格式定点数说明

Q 格式是固定小数点位置的定点数表示法：

- **Q31**: 32 位补码，小数点在 bit31 之后，数值范围 [-1, 0.9999999995]
  - `0x7FFFFFFF` ≈ +0.9999999995
  - `0x80000000` = -1.0
  - `0x40000000` = +0.5

- **Q15**: 16 位补码，数值范围 [-1, 0.9999695]
  - `0x7FFF` ≈ +0.9999695
  - `0x8000` = -1.0
  - `0x4000` = +0.5

- **Q7**: 8 位补码，数值范围 [-1, 0.9921875]
  - `0x7F` ≈ +0.9921875
  - `0x80` = -1.0
  - `0x40` = +0.5

**float ↔ Q 格式转换公式**:

```
q31_val = (int32_t)(float_val * 2147483648.0f)    // 乘以 2^31
q15_val = (int16_t)(float_val * 32768.0f)          // 乘以 2^15
q7_val  = (int8_t)(float_val * 128.0f)             // 乘以 2^7

float_val = (float)q31_val / 2147483648.0f
float_val = (float)q15_val / 32768.0f
float_val = (float)q7_val / 128.0f
```

## 如何链接使用

在 Keil MDK 项目中，链接 `arm_cortexM4lf_math.lib` 并添加头文件路径：

```c
#include "arm_math.h"          // 所有 DSP API 定义
#include "arm_const_structs.h" // 预定义的 FFT 常量结构体（使用 CFFT 时需要）
```

**Keil 工程配置**:
- 添加 `cmsis-dsp\arm_cortexM4lf_math.lib` 到工程
- 添加 `cmsis-dsp\include` 到头文件搜索路径
- 定义宏: `ARM_MATH_CM4`
- 启用 FPU: 编译选项 `--fp64` 或 `-mfpu=fpv4-sp-d16 -mfloat-abi=hard`

## 选择 f32 还是 Q 格式？

| 场景 | 推荐类型 | 原因 |
|------|---------|------|
| 传感器数据处理、音频 | `f32` | GD32F303 有 FPU，浮点运算几乎不耗时 |
| 控制环路 (PID 等) | `f32` | 精度高、无需担心溢出 |
| 无线通信基带 | `q15` / `q31` | 定点数在低端 MCU 上更快 |
| 大量长序列卷积 | `q15` | 16 位数据量减半，可处理更长序列 |
| 你的 GD32F303CBT6 项目 | **`f32`** | 有 FPU，推荐全部使用浮点变体 |

## 性能参考

以下数据基于 GD32F303CBT6 @ 120MHz 实测（来自分组测试日志）：

| 函数 | 测试规模 | Cycles |
|------|---------|--------|
| arm_add_f32 | 8 元素 | 95 |
| arm_dot_prod_f32 | 8 元素 | 100 |
| arm_cmplx_mag_f32 | 4 复元素 | 293 |
| arm_fir_f32 | 16 阶, 16 样本块 | 1080 |
| arm_lms_f32 | 16 阶, 32 样本块 | 11279 |
| arm_mat_inverse_f32 | 3×3 | 1498 |
| arm_cfft_f32 | 256 点 | 29563 |
| arm_rfft_fast_f32 | 256 点 | 17650 |
| arm_sin_f32 | — | 64 |
| arm_pid_f32 | — | 4 |
