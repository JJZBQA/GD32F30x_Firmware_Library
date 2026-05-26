# 统计函数 (Statistics Functions)

**分类编号**: `08_Statistics.md`  
**函数数量**: 23  
**头文件**: `arm_math.h`  
**链接库**: `arm_cortexM4lf_math.lib`

---

## 概述

Statistics 类别提供向量数据的常见统计量计算函数，包括功率、均值、方差、标准差、均方根以及最小/最大值查找。

本类别包含 7 个子功能组，每组提供多个数据类型变体：

| 子功能 | 函数数 | 数据类型 |
|--------|--------|----------|
| 功率 (Power) | 4 | `f32`, `q31`, `q15`, `q7` |
| 均值 (Mean) | 4 | `f32`, `q31`, `q15`, `q7` |
| 方差 (Variance) | 3 | `f32`, `q31`, `q15` |
| 标准差 (Std) | 3 | `f32`, `q31`, `q15` |
| 均方根 (RMS) | 3 | `f32`, `q31`, `q15` |
| 最小值 (Min) | 4 | `f32`, `q31`, `q15`, `q7` |
| 最大值 (Max) | 4 | `f32`, `q31`, `q15`, `q7` |

> **注**: 方差、标准差和均方根函数仅提供 `f32`、`q31`、`q15` 三种变体，无 `q7` 版本。

---

## 1. 功率函数 (Power)

### arm_power_f32 — 浮点向量功率（平方和）

计算浮点向量所有元素的平方和：`pResult = Σ(pSrc[n]²)`。

#### 原型

```c
void arm_power_f32(
    const float32_t * pSrc,
          uint32_t   blockSize,
          float32_t * pResult);
```

#### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrc` | in | `const float32_t*` | 输入向量 |
| `blockSize` | in | `uint32_t` | 向量长度 |
| `pResult` | out | `float32_t*` | 输出功率值 |

#### 返回值

无返回值。

#### 示例代码

```c
#include "arm_math.h"

void power_f32_demo(void)
{
    float32_t samples[4] = {1.0f, 2.0f, 3.0f, 4.0f};
    float32_t result;

    arm_power_f32(samples, 4, &result);
    // result = 1² + 2² + 3² + 4² = 30.0f

    // 计算信号能量：对 ADC 采集到的电压值求平方和
    float32_t adc_buffer[8] = {0.5f, 1.2f, -0.8f, 0.3f, -0.1f, 0.9f, -1.1f, 0.6f};
    float32_t energy;
    arm_power_f32(adc_buffer, 8, &energy);
    // energy 即为信号能量
}
```

---

### arm_power_q31 — Q31 定点向量功率

计算 Q31 定点向量的平方和，结果为 Q63 格式（64 位）以防止累加过程中溢出。

#### 原型

```c
void arm_power_q31(
    const q31_t * pSrc,
          uint32_t blockSize,
          q63_t *  pResult);
```

#### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrc` | in | `const q31_t*` | Q31 格式输入向量 |
| `blockSize` | in | `uint32_t` | 向量长度 |
| `pResult` | out | `q63_t*` | Q63 格式输出功率值 |

#### 示例代码

```c
#include "arm_math.h"

void power_q31_demo(void)
{
    // 对应浮点值 [0.5, 0.25, -0.5, 1.0)
    q31_t samples[4] = {0x40000000, 0x20000000, 0xC0000000, 0x7FFFFFFF};
    q63_t result;

    arm_power_q31(samples, 4, &result);
    // result = Σ(samples²)，以 Q63 格式存储
}
```

#### 注意事项

Q31 取值范围 `[-1, +1)`，平方后范围 `[0, +1]`。使用 Q63（64 位）累加可安全处理最多 2³¹ 个采样点而不会溢出。若需转换为浮点值：`float_val = (float)result / 9223372036854775808.0f`（除以 2^63）。

---

### arm_power_q15 — Q15 定点向量功率

计算 Q15 定点向量的平方和，结果为 Q63 格式（64 位）。

#### 原型

```c
void arm_power_q15(
    const q15_t * pSrc,
          uint32_t blockSize,
          q63_t *  pResult);
```

#### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrc` | in | `const q15_t*` | Q15 格式输入向量 |
| `blockSize` | in | `uint32_t` | 向量长度 |
| `pResult` | out | `q63_t*` | Q63 格式输出功率值 |

#### 示例代码

```c
#include "arm_math.h"

void power_q15_demo(void)
{
    q15_t samples[4] = {0x4000, 0x2000, 0xC000, 0x7FFF};
    q63_t result;

    arm_power_q15(samples, 4, &result);
    // result = Σ(samples²)，Q63 格式
}
```

#### 注意事项

Q15 取值范围 `[-1, +1)`。虽然输入是 16 位，但累加器使用 64 位防止中间结果溢出，可安全处理非常长的序列。

---

### arm_power_q7 — Q7 定点向量功率

计算 Q7 定点向量的平方和，结果为 Q31 格式（32 位）。

#### 原型

```c
void arm_power_q7(
    const q7_t * pSrc,
          uint32_t blockSize,
          q31_t *  pResult);
```

#### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrc` | in | `const q7_t*` | Q7 格式输入向量 |
| `blockSize` | in | `uint32_t` | 向量长度 |
| `pResult` | out | `q31_t*` | Q31 格式输出功率值 |

#### 注意事项

Q7 取值范围 `[-1, +1)`。Q7 精度最低（7 位小数），适合处理 8 位传感器原始数据（如麦克风 PDM 输出）或图像像素值。输出为 Q31 格式（32 位），可安全累加大量数据。

---

## 2. 均值函数 (Mean)

### arm_mean_f32 — 浮点向量均值

计算浮点向量的算术平均值：`pResult = (Σ pSrc[n]) / blockSize`。

#### 原型

```c
void arm_mean_f32(
    const float32_t * pSrc,
          uint32_t   blockSize,
          float32_t * pResult);
```

#### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrc` | in | `const float32_t*` | 输入向量 |
| `blockSize` | in | `uint32_t` | 向量长度 |
| `pResult` | out | `float32_t*` | 输出均值 |

#### 示例代码

```c
#include "arm_math.h"

void mean_f32_demo(void)
{
    float32_t samples[8] = {1.0f, 2.0f, 3.0f, 4.0f, 5.0f, 6.0f, 7.0f, 8.0f};
    float32_t result;

    arm_mean_f32(samples, 8, &result);
    // result = (1+2+3+4+5+6+7+8)/8 = 4.5

    // ADC 采样去直流分量
    float32_t adc[10] = {1.1f, 1.0f, 1.2f, 0.9f, 1.1f, 1.0f, 1.1f, 0.8f, 1.2f, 1.0f};
    float32_t dc_offset;
    arm_mean_f32(adc, 10, &dc_offset);
    // dc_offset ≈ 1.04 — 即为直流分量，后续可将每个采样点减以此值去除直流
}
```

---

### arm_mean_q31 — Q31 定点向量均值

#### 原型

```c
void arm_mean_q31(
    const q31_t * pSrc,
          uint32_t blockSize,
          q31_t *  pResult);
```

#### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrc` | in | `const q31_t*` | Q31 格式输入向量 |
| `blockSize` | in | `uint32_t` | 向量长度 |
| `pResult` | out | `q31_t*` | Q31 格式输出均值 |

#### 示例代码

```c
#include "arm_math.h"

void mean_q31_demo(void)
{
    // 对应浮点 [0.5, 0.25, 0.0, 0.25]
    q31_t samples[4] = {0x40000000, 0x20000000, 0x00000000, 0x20000000};
    q31_t result;

    arm_mean_q31(samples, 4, &result);
    // result ≈ 0x20000000 (对应浮点 0.25)
}
```

---

### arm_mean_q15 — Q15 定点向量均值

#### 原型

```c
void arm_mean_q15(
    const q15_t * pSrc,
          uint32_t blockSize,
          q15_t *  pResult);
```

#### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrc` | in | `const q15_t*` | Q15 格式输入向量 |
| `blockSize` | in | `uint32_t` | 向量长度 |
| `pResult` | out | `q15_t*` | Q15 格式输出均值 |

---

### arm_mean_q7 — Q7 定点向量均值

#### 原型

```c
void arm_mean_q7(
    const q7_t * pSrc,
          uint32_t blockSize,
          q7_t *   pResult);
```

#### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrc` | in | `const q7_t*` | Q7 格式输入向量 |
| `blockSize` | in | `uint32_t` | 向量长度 |
| `pResult` | out | `q7_t*` | Q7 格式输出均值 |

#### 注意事项

定点数均值函数内部使用更高精度的累加器（Q31 或 Q63），计算完总和后再除以 blockSize 并缩回到原格式。这种处理方式避免了中间累加时的精度损失。

---

## 3. 方差函数 (Variance)

### arm_var_f32 — 浮点向量方差（无偏估计）

计算浮点向量的样本方差（无偏估计，除数为 N-1）：

```
mean = Σ(pSrc[n]) / blockSize
var  = Σ((pSrc[n] - mean)²) / (blockSize - 1)
```

#### 原型

```c
void arm_var_f32(
    const float32_t * pSrc,
          uint32_t   blockSize,
          float32_t * pResult);
```

#### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrc` | in | `const float32_t*` | 输入向量 |
| `blockSize` | in | `uint32_t` | 向量长度 |
| `pResult` | out | `float32_t*` | 输出方差 |

#### 示例代码

```c
#include "arm_math.h"

void var_f32_demo(void)
{
    float32_t samples[5] = {2.0f, 4.0f, 4.0f, 4.0f, 6.0f};
    float32_t result;

    arm_var_f32(samples, 5, &result);
    // mean = 4.0
    // var = ((2-4)² + (4-4)² + (4-4)² + (4-4)² + (6-4)²) / (5-1)
    //     = (4 + 0 + 0 + 0 + 4) / 4 = 2.0

    // 传感器噪声方差估计
    float32_t noise_buf[100];  // 假设已填充静态环境下 100 次加速度计读数
    float32_t noise_var;
    arm_var_f32(noise_buf, 100, &noise_var);
    // noise_var 越小说明传感器越稳定
}
```

#### 注意事项

本函数实现的是**样本方差**（sample variance），即除数为 `N-1`（贝塞尔校正，Bessel's correction），用于从样本估计总体方差的无偏估计。若需要总体方差（除数为 N），请手动计算：`population_var = sample_var * (N-1) / N`。

---

### arm_var_q31 — Q31 定点向量方差

#### 原型

```c
void arm_var_q31(
    const q31_t * pSrc,
          uint32_t blockSize,
          q31_t *  pResult);
```

#### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrc` | in | `const q31_t*` | Q31 格式输入向量 |
| `blockSize` | in | `uint32_t` | 向量长度 |
| `pResult` | out | `q31_t*` | Q31 格式输出方差 |

#### 示例代码

```c
#include "arm_math.h"

void var_q31_demo(void)
{
    // 对应浮点 [0.5, 0.25, 0.5, 0.75]
    q31_t samples[4] = {0x40000000, 0x20000000, 0x40000000, 0x60000000};
    q31_t result;

    arm_var_q31(samples, 4, &result);
    // mean = 0.5
    // var = ((0.5-0.5)² + (0.25-0.5)² + (0.5-0.5)² + (0.75-0.5)²) / 3
    //     = (0 + 0.0625 + 0 + 0.0625) / 3 ≈ 0.04167
}
```

---

### arm_var_q15 — Q15 定点向量方差

#### 原型

```c
void arm_var_q15(
    const q15_t * pSrc,
          uint32_t blockSize,
          q15_t *  pResult);
```

#### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrc` | in | `const q15_t*` | Q15 格式输入向量 |
| `blockSize` | in | `uint32_t` | 向量长度 |
| `pResult` | out | `q15_t*` | Q15 格式输出方差 |

#### 注意事项

定点数方差内部计算涉及平方和，为防止中间结果溢出，使用 64 位累加器处理。但由于 Q31/Q15 输出类型限制，当方差值非常小或 blockSize 非常大时可能有精度损失。

---

## 4. 标准差函数 (Standard Deviation)

### arm_std_f32 — 浮点向量标准差

计算浮点向量的样本标准差（方差的平方根）：`std = √var`。

#### 原型

```c
void arm_std_f32(
    const float32_t * pSrc,
          uint32_t   blockSize,
          float32_t * pResult);
```

#### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrc` | in | `const float32_t*` | 输入向量 |
| `blockSize` | in | `uint32_t` | 向量长度 |
| `pResult` | out | `float32_t*` | 输出标准差 |

#### 示例代码

```c
#include "arm_math.h"

void std_f32_demo(void)
{
    // 两组数据，均值相同但离散程度不同
    float32_t set_a[5] = {4.0f, 4.0f, 4.0f, 4.0f, 4.0f};  // 全部相等
    float32_t set_b[5] = {2.0f, 4.0f, 4.0f, 4.0f, 6.0f};  // 有波动
    float32_t std_a, std_b;

    arm_std_f32(set_a, 5, &std_a);
    arm_std_f32(set_b, 5, &std_b);
    // std_a = 0.0 (无离散)
    // std_b ≈ 1.414 (√2)

    // 温度传感器读数稳定性判断
    float32_t temp_readings[10] = {25.1f, 25.0f, 25.2f, 25.0f, 25.1f,
                                   25.0f, 25.1f, 25.2f, 25.0f, 25.1f};
    float32_t temp_std;
    arm_std_f32(temp_readings, 10, &temp_std);
    // temp_std ≈ 0.074 — 标准差很小，温度稳定
}
```

#### 注意事项

标准差与方差的关系是 `std = √var`。标准差与原始数据单位相同，比方差更直观。对于正态分布数据，约 68% 的数据落在 `mean ± 1σ` 范围内，95% 在 `mean ± 2σ` 范围内。

---

### arm_std_q31 — Q31 定点向量标准差

#### 原型

```c
void arm_std_q31(
    const q31_t * pSrc,
          uint32_t blockSize,
          q31_t *  pResult);
```

#### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrc` | in | `const q31_t*` | Q31 格式输入向量 |
| `blockSize` | in | `uint32_t` | 向量长度 |
| `pResult` | out | `q31_t*` | Q31 格式输出标准差 |

---

### arm_std_q15 — Q15 定点向量标准差

#### 原型

```c
void arm_std_q15(
    const q15_t * pSrc,
          uint32_t blockSize,
          q15_t *  pResult);
```

#### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrc` | in | `const q15_t*` | Q15 格式输入向量 |
| `blockSize` | in | `uint32_t` | 向量长度 |
| `pResult` | out | `q15_t*` | Q15 格式输出标准差 |

#### 注意事项

标准差函数内部调用方差函数后通过 `arm_sqrt` 计算平方根。定点数版本的平方根运算使用牛顿-拉夫森迭代法，在无 FPU 的 MCU 上也能高效运行。在有 FPU 的 GD32F303 上，推荐使用 `arm_std_f32`。

---

## 5. 均方根函数 (RMS)

### arm_rms_f32 — 浮点向量均方根

计算浮点向量的均方根值：`rms = √(Σ(pSrc[n]²) / blockSize)`。

#### 原型

```c
void arm_rms_f32(
    const float32_t * pSrc,
          uint32_t   blockSize,
          float32_t * pResult);
```

#### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrc` | in | `const float32_t*` | 输入向量 |
| `blockSize` | in | `uint32_t` | 向量长度 |
| `pResult` | out | `float32_t*` | 输出均方根值 |

#### 示例代码

```c
#include "arm_math.h"
#include "arm_const_structs.h"

void rms_f32_demo(void)
{
    // 正弦波 RMS 值：对于 A*sin(ωt)，其 RMS = A/√2
    float32_t sine_wave[32];
    float32_t amplitude = 2.0f;
    float32_t rms_value;

    // 生成一个周期的正弦波
    for (int i = 0; i < 32; i++)
        sine_wave[i] = amplitude * arm_sin_f32(2.0f * PI * i / 32.0f);

    arm_rms_f32(sine_wave, 32, &rms_value);
    // rms_value ≈ amplitude / √2 ≈ 2.0 / 1.4142 ≈ 1.414

    // 音频信号 RMS 电平测量
    float32_t audio_chunk[64];  // 假设已填充音频 ADC 数据
    float32_t audio_rms;
    arm_rms_f32(audio_chunk, 64, &audio_rms);
    // audio_rms 反映信号的能量水平，用于音量指示或自动增益控制(AGC)
}
```

#### 应用说明

RMS 是信号处理中最常用的统计量之一，广泛用于：
- **音频/电信号的电平测量**：交流电压的 RMS 值等于产生相同热效应的直流电压
- **振动分析**：加速度信号的 RMS 值反映振动能量
- **噪声估计**：白噪声的 RMS 表示噪声强度
- **电力系统**：交流电流/电压的有效值

---

### arm_rms_q31 — Q31 定点向量均方根

#### 原型

```c
void arm_rms_q31(
    const q31_t * pSrc,
          uint32_t blockSize,
          q31_t *  pResult);
```

#### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrc` | in | `const q31_t*` | Q31 格式输入向量 |
| `blockSize` | in | `uint32_t` | 向量长度 |
| `pResult` | out | `q31_t*` | Q31 格式输出均方根值 |

---

### arm_rms_q15 — Q15 定点向量均方根

#### 原型

```c
void arm_rms_q15(
    const q15_t * pSrc,
          uint32_t blockSize,
          q15_t *  pResult);
```

#### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrc` | in | `const q15_t*` | Q15 格式输入向量 |
| `blockSize` | in | `uint32_t` | 向量长度 |
| `pResult` | out | `q15_t*` | Q15 格式输出均方根值 |

#### 注意事项

Q15 RMS 在音频处理中很常用——音频编解码器通常以 Q15 格式输出采样值。计算 RMS 时，平方和中间结果使用 Q63 累加以防止溢出，最终除以 blockSize 再求平方根。

---

## 6. 最小值函数 (Min)

### arm_min_f32 — 浮点向量最小值和索引

查找浮点向量中的最小值及其在数组中的位置。

#### 原型

```c
void arm_min_f32(
    const float32_t * pSrc,
          uint32_t   blockSize,
          float32_t * pResult,
          uint32_t * pIndex);
```

#### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrc` | in | `const float32_t*` | 输入向量 |
| `blockSize` | in | `uint32_t` | 向量长度 |
| `pResult` | out | `float32_t*` | 最小值 |
| `pIndex` | out | `uint32_t*` | 最小值所在索引（从 0 开始） |

#### 示例代码

```c
#include "arm_math.h"

void min_f32_demo(void)
{
    float32_t samples[8] = {3.0f, 1.5f, 4.0f, -2.0f, 0.5f, 6.0f, -2.0f, 8.0f};
    float32_t min_val;
    uint32_t  min_idx;

    arm_min_f32(samples, 8, &min_val, &min_idx);
    // min_val = -2.0f
    // min_idx = 3  (第一个最小值出现的位置)

    // 使用时序信号峰值检测后的最小值
    float32_t envelope[10] = {0.8f, 0.6f, 0.3f, 0.1f, 0.0f, 0.1f, 0.4f, 0.7f, 0.9f, 0.5f};
    arm_min_f32(envelope, 10, &min_val, &min_idx);
    // min_val = 0.0f, min_idx = 4
}
```

#### 注意事项

当存在多个相同最小值时，`pIndex` 返回**第一个**最小值出现的索引。此规则同样适用于所有定点数变体。

---

### arm_min_q31 — Q31 定点向量最小值

#### 原型

```c
void arm_min_q31(
    const q31_t * pSrc,
          uint32_t blockSize,
          q31_t *  pResult,
          uint32_t * pIndex);
```

#### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrc` | in | `const q31_t*` | Q31 格式输入向量 |
| `blockSize` | in | `uint32_t` | 向量长度 |
| `pResult` | out | `q31_t*` | Q31 格式最小值 |
| `pIndex` | out | `uint32_t*` | 最小值的索引 |

#### 示例代码

```c
#include "arm_math.h"

void min_q31_demo(void)
{
    // 对应浮点 [0.5, -0.5, 0.25, -0.25]
    q31_t samples[4] = {0x40000000, 0xC0000000, 0x20000000, 0xE0000000};
    q31_t min_val;
    uint32_t min_idx;

    arm_min_q31(samples, 4, &min_val, &min_idx);
    // min_val = 0xC0000000 (对应浮点 -0.5)
    // min_idx = 1
}
```

---

### arm_min_q15 — Q15 定点向量最小值

#### 原型

```c
void arm_min_q15(
    const q15_t * pSrc,
          uint32_t blockSize,
          q15_t *  pResult,
          uint32_t * pIndex);
```

#### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrc` | in | `const q15_t*` | Q15 格式输入向量 |
| `blockSize` | in | `uint32_t` | 向量长度 |
| `pResult` | out | `q15_t*` | Q15 格式最小值 |
| `pIndex` | out | `uint32_t*` | 最小值的索引 |

---

### arm_min_q7 — Q7 定点向量最小值

#### 原型

```c
void arm_min_q7(
    const q7_t * pSrc,
          uint32_t blockSize,
          q7_t *   pResult,
          uint32_t * pIndex);
```

#### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrc` | in | `const q7_t*` | Q7 格式输入向量 |
| `blockSize` | in | `uint32_t` | 向量长度 |
| `pResult` | out | `q7_t*` | Q7 格式最小值 |
| `pIndex` | out | `uint32_t*` | 最小值的索引 |

---

## 7. 最大值函数 (Max)

### arm_max_f32 — 浮点向量最大值和索引

查找浮点向量中的最大值及其在数组中的位置。

#### 原型

```c
void arm_max_f32(
    const float32_t * pSrc,
          uint32_t   blockSize,
          float32_t * pResult,
          uint32_t * pIndex);
```

#### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrc` | in | `const float32_t*` | 输入向量 |
| `blockSize` | in | `uint32_t` | 向量长度 |
| `pResult` | out | `float32_t*` | 最大值 |
| `pIndex` | out | `uint32_t*` | 最大值所在索引（从 0 开始） |

#### 示例代码

```c
#include "arm_math.h"

void max_f32_demo(void)
{
    float32_t samples[8] = {3.0f, 1.5f, 4.0f, -2.0f, 0.5f, 6.0f, -2.0f, 8.0f};
    float32_t max_val;
    uint32_t  max_idx;

    arm_max_f32(samples, 8, &max_val, &max_idx);
    // max_val = 8.0f
    // max_idx = 7

    // 脉冲检测：查找信号中的峰值
    float32_t pulse[10] = {0.1f, 0.2f, 0.1f, 3.5f, 0.2f, 0.1f, 0.0f, 0.1f, 0.2f, 0.1f};
    arm_max_f32(pulse, 10, &max_val, &max_idx);
    // max_val = 3.5f, max_idx = 3 — 定位到脉冲位置
}
```

---

### arm_max_q31 — Q31 定点向量最大值

#### 原型

```c
void arm_max_q31(
    const q31_t * pSrc,
          uint32_t blockSize,
          q31_t *  pResult,
          uint32_t * pIndex);
```

#### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrc` | in | `const q31_t*` | Q31 格式输入向量 |
| `blockSize` | in | `uint32_t` | 向量长度 |
| `pResult` | out | `q31_t*` | Q31 格式最大值 |
| `pIndex` | out | `uint32_t*` | 最大值的索引 |

#### 示例代码

```c
#include "arm_math.h"

void max_q31_demo(void)
{
    q31_t samples[4] = {0x40000000, 0x7FFFFFFF, 0x20000000, 0xE0000000};
    q31_t max_val;
    uint32_t max_idx;

    arm_max_q31(samples, 4, &max_val, &max_idx);
    // max_val = 0x7FFFFFFF (对应浮点 +1.0，Q31 最大值)
    // max_idx = 1
}
```

---

### arm_max_q15 — Q15 定点向量最大值

#### 原型

```c
void arm_max_q15(
    const q15_t * pSrc,
          uint32_t blockSize,
          q15_t *  pResult,
          uint32_t * pIndex);
```

#### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrc` | in | `const q15_t*` | Q15 格式输入向量 |
| `blockSize` | in | `uint32_t` | 向量长度 |
| `pResult` | out | `q15_t*` | Q15 格式最大值 |
| `pIndex` | out | `uint32_t*` | 最大值的索引 |

---

### arm_max_q7 — Q7 定点向量最大值

#### 原型

```c
void arm_max_q7(
    const q7_t * pSrc,
          uint32_t blockSize,
          q7_t *   pResult,
          uint32_t * pIndex);
```

#### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrc` | in | `const q7_t*` | Q7 格式输入向量 |
| `blockSize` | in | `uint32_t` | 向量长度 |
| `pResult` | out | `q7_t*` | Q7 格式最大值 |
| `pIndex` | out | `uint32_t*` | 最大值的索引 |

---

## 性能参考

以下为 GD32F303CBT6 @ 120MHz 实测周期数（blockSize = 8）：

| 函数 | 周期数 | 说明 |
|------|--------|------|
| `arm_power_f32` | ~100 | 8 元素平方和 |
| `arm_power_q31` | ~180 | Q31 乘加，含 64 位累加 |
| `arm_mean_f32` | ~90 | 累加后除法 |
| `arm_var_f32` | ~300 | 需遍历两次（求均值+方差） |
| `arm_std_f32` | ~310 | 含平方根运算 |
| `arm_rms_f32` | ~120 | 平方和 + 除法 + 平方根 |
| `arm_min_f32` | ~70 | 一次遍历 + 比较 |
| `arm_max_f32` | ~70 | 同 min |

## 选择指南

| 应用场景 | 推荐函数 | 原因 |
|----------|---------|------|
| 信号能量估计 | `arm_power_f32` | 直接计算平方和 |
| 直流分量去除 | `arm_mean_f32` | 计算信号偏移量 |
| 信号离散程度 | `arm_var_f32` / `arm_std_f32` | 评估波动范围 |
| 交流信号有效值 | `arm_rms_f32` | 等同电压/电流有效值 |
| 波形峰值/谷值检测 | `arm_max_f32` / `arm_min_f32` | 同时返回位置索引 |
| 音频电平（浮点系统） | `arm_rms_f32` | 对耳感知音量 |
| 音频电平（定点编解码器） | `arm_rms_q15` | 直接处理编解码器输出 |
| 传感器异常检测 | `arm_std_f32` | 超过 3σ 视为异常 |
| 小内存/无 FPU 的 MCU | Q15/Q31 变体 | 定点运算，无浮点开销 |

---

## 数据流关系图

以下展示统计函数之间的依赖关系，方便理解内部实现：

```
输入信号 → arm_power → 平方和
输入信号 → arm_mean → 均值
输入信号 → arm_mean + arm_power → arm_var → 方差
输入信号 → arm_mean + arm_power → arm_var → arm_std → 标准差
输入信号 → arm_power → arm_rms → 均方根
输入信号 → arm_min → 最小值 + 索引
输入信号 → arm_max → 最大值 + 索引
```

> **注**: `arm_var`、`arm_std`、`arm_rms` 内部均依赖 `arm_power` 计算平方和。

---

*文档版本: v1.0 — 对应 CMSIS-DSP V1.6.0*
