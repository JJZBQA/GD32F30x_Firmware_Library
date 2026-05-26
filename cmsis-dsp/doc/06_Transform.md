# 变换函数 (Transform Functions)

**CMSIS-DSP V1.6.0** — 36 个函数，覆盖 CFFT（复数 FFT）、RFFT（实数 FFT）和 DCT4（离散余弦变换 IV 型）

---

## 复数 FFT 数据存储格式

CMSIS-DSP 的 CFFT 使用 **交错复数格式**：实部和虚部在数组中交替排列，索引 `[0,1,2,3,...,2N-2,2N-1]` 对应 `[Re0, Im0, Re1, Im1, ..., Re(N-1), Im(N-1)]`。

因此，N 点 CFFT 需要 `2 * N` 个 `float32_t` 元素的缓冲区。

---

## 1. arm_cfft_f32 / arm_cfft_q31 / arm_cfft_q15 — 当前推荐 CFFT API

CMSIS-DSP 提供的 **混合基**（radix-4/radix-2 自动选择）FFT 实现。无需手动初始化实例，直接使用 `arm_const_structs.h` 中预定义的常量结构体。

### 原型

```c
void arm_cfft_f32(
    const arm_cfft_instance_f32 *S,
    float32_t *p1,
    uint8_t ifftFlag,
    uint8_t bitReverseFlag);

void arm_cfft_q31(
    const arm_cfft_instance_q31 *S,
    q31_t *p1,
    uint8_t ifftFlag,
    uint8_t bitReverseFlag);

void arm_cfft_q15(
    const arm_cfft_instance_q15 *S,
    q15_t *p1,
    uint8_t ifftFlag,
    uint8_t bitReverseFlag);
```

### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `S` | 输入 | `const arm_cfft_instance_f32*` | 预定义的 FFT 常量结构体指针，指定变换长度 |
| `p1` | 输入/输出 | `float32_t*` | 指向复数数据数组，长度 `2 * fftLen`（实部+虚部交错） |
| `ifftFlag` | 输入 | `uint8_t` | `0` = 正向 FFT，`1` = 反向 IFFT |
| `bitReverseFlag` | 输入 | `uint8_t` | 通常为 `1`（使能内部位反转）；`0` = 跳过位反转（输出为乱序） |

### 预定义常量（来自 arm_const_structs.h）

```c
extern const arm_cfft_instance_f32 arm_cfft_sR_f32_len16;
extern const arm_cfft_instance_f32 arm_cfft_sR_f32_len32;
extern const arm_cfft_instance_f32 arm_cfft_sR_f32_len64;
extern const arm_cfft_instance_f32 arm_cfft_sR_f32_len128;
extern const arm_cfft_instance_f32 arm_cfft_sR_f32_len256;
extern const arm_cfft_instance_f32 arm_cfft_sR_f32_len512;
extern const arm_cfft_instance_f32 arm_cfft_sR_f32_len1024;
extern const arm_cfft_instance_f32 arm_cfft_sR_f32_len2048;
extern const arm_cfft_instance_f32 arm_cfft_sR_f32_len4096;
```

Q31 和 Q15 版本有相同命名规则的常量（`arm_cfft_sR_q31_len*` / `arm_cfft_sR_q15_len*`）。

### 返回值

无（`void`）。结果原地覆盖 `p1` 缓冲区。

### 示例代码

```c
#include "arm_math.h"
#include "arm_const_structs.h"
#include <stdio.h>
#include <math.h>

#define FFT_LEN 256

void demo_cfft(void)
{
    float32_t input[2 * FFT_LEN];
    float32_t mag[FFT_LEN];
    uint32_t i;

    // 构造 256 点正弦波输入：sin(2*pi*10*t)，采样率归一化
    for (i = 0; i < FFT_LEN; i++) {
        input[2 * i]     = sinf(2.0f * PI * 10.0f * i / (float32_t)FFT_LEN);
        input[2 * i + 1] = 0.0f;        // 虚部为零
    }

    // 执行 256 点 CFFT（使用预定义常量）
    arm_cfft_f32(&arm_cfft_sR_f32_len256, input, 0, 1);

    // 计算幅度谱
    arm_cmplx_mag_f32(input, mag, FFT_LEN);

    // 打印前 20 个谱线
    for (i = 0; i < 20; i++) {
        printf("mag[%3u] = %f\n", i, mag[i]);
    }
}
```

### IFFT 示例

```c
void demo_cifft(void)
{
    float32_t data[2 * FFT_LEN];
    uint32_t i;

    // 构造一个频域脉冲（直流分量 = 1.0）
    for (i = 0; i < 2 * FFT_LEN; i++) data[i] = 0.0f;
    data[0] = FFT_LEN;  // Re[0] = FFT_LEN，使得 IFFT 后时域幅值为 1.0

    // IFFT
    arm_cfft_f32(&arm_cfft_sR_f32_len256, data, 1, 1);

    // 此时 data[0] = 1.0, data[1] = 0.0, ...
}
```

### 注意事项

- **原地运算**：输入输出共用 `p1` 缓冲区，FFT 结果覆盖输入数据
- **IFFT 缩放**：IFFT 结果需要除以 `fftLen` 才能得到原始时域幅值。CMSIS-DSP 的 `arm_cfft_f32` 在 IFFT 后 **不自动缩放**，公式：`x[n] = (1/N) * Σ X[k] * e^(j2πkn/N)`
- **支持长度**：16, 32, 64, 128, 256, 512, 1024, 2048, 4096
- **bitReverseFlag**：绝大多数情况下应设置为 `1`。设 `0` 可用于流式处理或配合外部位反转
- 必须包含 `arm_const_structs.h` 才能使用预定义常量

---

## 2. 已废弃的 CFFT API（旧版）

### arm_cfft_radix4_f32 / arm_cfft_radix2_f32

旧版 API，需要先调用 `arm_cfft_radix4_init_f32()` 或 `arm_cfft_radix2_init_f32()` 初始化实例结构体，然后调用处理函数。

#### 原型

```c
/* 初始化函数 */
arm_status arm_cfft_radix4_init_f32(
    arm_cfft_radix4_instance_f32 *S,
    uint16_t fftLen,
    uint8_t ifftFlag,
    uint8_t bitReverseFlag);

arm_status arm_cfft_radix2_init_f32(
    arm_cfft_radix2_instance_f32 *S,
    uint16_t fftLen,
    uint8_t ifftFlag,
    uint8_t bitReverseFlag);

/* 处理函数 */
void arm_cfft_radix4_f32(
    const arm_cfft_radix4_instance_f32 *S,
    float32_t *pSrc);

void arm_cfft_radix2_f32(
    const arm_cfft_radix2_instance_f32 *S,
    float32_t *pSrc);
```

#### 注意事项

- radix-4 仅支持 `fftLen` 为 4 的幂（16, 64, 256, 1024, 4096）
- radix-2 支持所有 2 的幂长度
- 初始化时指定的 `ifftFlag` / `bitReverseFlag` 固定在该实例的生命周期内
- **新项目应使用 `arm_cfft_f32`**，该 API 已标注 `/* Deprecated */`

---

## 3. arm_rfft_f32 — 实数 FFT（旧版 API）

实数输入的 FFT 利用共轭对称性，在内部使用 N/2 点 CFFT 完成 N 点实数变换，节省约一半计算量和存储。

### 原型

```c
arm_status arm_rfft_init_f32(
    arm_rfft_instance_f32 *S,
    arm_cfft_radix4_instance_f32 *S_CFFT,
    uint32_t fftLenReal,
    uint32_t ifftFlagR,
    uint32_t bitReverseFlag);

void arm_rfft_f32(
    const arm_rfft_instance_f32 *S,
    float32_t *pSrc,
    float32_t *pDst);
```

### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `S` | 输入 | `arm_rfft_instance_f32*` | RFFT 实例（初始化时内部绑定 CFFT 实例） |
| `S_CFFT` | 输入 | `arm_cfft_radix4_instance_f32*` | 旧版 radix-4 CFFT 实例（需提前初始化） |
| `fftLenReal` | 输入 | `uint32_t` | 实数序列长度 |
| `ifftFlagR` | 输入 | `uint32_t` | `0` = 正向 RFFT，`1` = 反向 RIFFT |
| `bitReverseFlag` | 输入 | `uint32_t` | 位反转标志 |
| `pSrc` | 输入 | `float32_t*` | 输入实数数组，长度 `fftLenReal` |
| `pDst` | 输出 | `float32_t*` | 输出数组（复数交错，长度 `fftLenReal`） |

### 注意事项

- 初始化流程较复杂，需要先单独初始化 `arm_cfft_radix4_instance_f32`
- radix-4 CFFT 的限制同样适用于此：fftLenReal 需为 4 的幂
- **新项目推荐使用 `arm_rfft_fast_f32`**

---

## 4. arm_rfft_fast_f32 — 实数 FFT（推荐 API）

新版推荐的实数 FFT API，初始化简单，内部自动管理 CFFT，使用更方便。

### 原型

```c
arm_status arm_rfft_fast_init_f32(
    arm_rfft_fast_instance_f32 *S,
    uint16_t fftLen);

void arm_rfft_fast_f32(
    arm_rfft_fast_instance_f32 *S,
    float32_t *p,
    float32_t *pOut,
    uint8_t ifftFlag);
```

初始化函数也有每个长度专用的版本（无需计算参数）：

```c
arm_status arm_rfft_32_fast_init_f32(arm_rfft_fast_instance_f32 *S);
arm_status arm_rfft_64_fast_init_f32(arm_rfft_fast_instance_f32 *S);
arm_status arm_rfft_128_fast_init_f32(arm_rfft_fast_instance_f32 *S);
arm_status arm_rfft_256_fast_init_f32(arm_rfft_fast_instance_f32 *S);
arm_status arm_rfft_512_fast_init_f32(arm_rfft_fast_instance_f32 *S);
arm_status arm_rfft_1024_fast_init_f32(arm_rfft_fast_instance_f32 *S);
arm_status arm_rfft_2048_fast_init_f32(arm_rfft_fast_instance_f32 *S);
arm_status arm_rfft_4096_fast_init_f32(arm_rfft_fast_instance_f32 *S);
```

### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `S` | 输入/输出 | `arm_rfft_fast_instance_f32*` | RFFT Fast 实例（需先初始化） |
| `fftLen` | 输入 | `uint16_t` | 实数序列长度 |
| `p` | 输入 | `float32_t*` | 输入实数数组，长度 `fftLen` |
| `pOut` | 输出 | `float32_t*` | 输出数组，长度 `fftLen`（交错复数格式，见下文） |
| `ifftFlag` | 输入 | `uint8_t` | `0` = 正向 RFFT，`1` = 反向 RIFFT |

### RFFT Fast 输出格式

正向 RFFT 输出为压缩的交错格式，长度为 fftLen：

```
索引:   0     1     2     ...   N/2   N/2+1  ...   N-1
数据:   Re0   Re1   Re2   ...  Re(N/2)  Im(N/2-1) ... Im1
```

其中：
- `pOut[0] = Re(0)` — 直流分量的实部
- `pOut[1..N/2-1]` — 正频率分量的实部
- `pOut[N/2]` — Nyquist 频率分量的实部
- `pOut[N/2+1..N-1]` — 正频率分量（无 DC 和 Nyquist）的虚部，**从 N/2-1 倒序排列**

即完整的复数谱（N/2+1 个复数）需要用户自行组装：
```
X[0]   = pOut[0] + j*0
X[k]   = pOut[k] + j*pOut[N-1-(k-1)]  对于 k = 1..N/2-1
X[N/2] = pOut[N/2] + j*0
```

### 示例代码

```c
#include "arm_math.h"
#include <stdio.h>
#include <math.h>

#define FFT_LEN 256

void demo_rfft_fast(void)
{
    arm_rfft_fast_instance_f32 rfft;
    float32_t input[FFT_LEN];
    float32_t output[FFT_LEN];
    float32_t mag[FFT_LEN / 2 + 1];
    uint32_t i;

    // 初始化 RFFT Fast 实例
    arm_rfft_fast_init_f32(&rfft, FFT_LEN);

    // 构造 256 点实数正弦波
    for (i = 0; i < FFT_LEN; i++) {
        input[i] = sinf(2.0f * PI * 10.0f * i / (float32_t)FFT_LEN);
    }

    // 执行 RFFT
    arm_rfft_fast_f32(&rfft, input, output, 0);

    // 计算幅度谱（仅前 N/2+1 个点有有效信息）
    // DC 分量
    mag[0] = fabsf(output[0]);

    // 中间频率分量
    for (i = 1; i < FFT_LEN / 2; i++) {
        float32_t re = output[i];
        float32_t im = output[FFT_LEN - i];  // 注意索引：虚部倒序排列
        mag[i] = sqrtf(re * re + im * im);
    }

    // Nyquist 分量
    mag[FFT_LEN / 2] = fabsf(output[FFT_LEN / 2]);

    // 打印有效谱线
    for (i = 0; i < 20 && i <= FFT_LEN / 2; i++) {
        printf("mag[%3u] = %f\n", i, mag[i]);
    }
}
```

### 与 CFFT 对比验证

```c
void demo_rfft_vs_cfft(void)
{
    arm_rfft_fast_instance_f32 rfft;
    float32_t real_in[FFT_LEN];
    float32_t real_out[FFT_LEN];

    // CFFT 需要 2*FFT_LEN 的复数缓冲区
    float32_t cmplx_in[2 * FFT_LEN];
    float32_t cmplx_mag[FFT_LEN];
    float32_t rfft_mag[FFT_LEN / 2 + 1];
    uint32_t i;

    // 初始化
    arm_rfft_fast_init_f32(&rfft, FFT_LEN);

    // 构造输入
    for (i = 0; i < FFT_LEN; i++) {
        real_in[i]            = sinf(2.0f * PI * 10.0f * i / (float32_t)FFT_LEN);
        cmplx_in[2 * i]       = real_in[i];
        cmplx_in[2 * i + 1]   = 0.0f;
    }

    // RFFT Fast
    arm_rfft_fast_f32(&rfft, real_in, real_out, 0);

    // CFFT
    arm_cfft_f32(&arm_cfft_sR_f32_len256, cmplx_in, 0, 1);
    arm_cmplx_mag_f32(cmplx_in, cmplx_mag, FFT_LEN);

    // 此时 cmplx_mag[k] 应与 rfft_mag[k] 一致（误差在浮点精度范围内）
    for (i = 0; i <= FFT_LEN / 2; i++) {
        float32_t re = (i == 0) ? real_out[0] :
                       (i == FFT_LEN / 2) ? real_out[FFT_LEN / 2] :
                       real_out[i];
        float32_t im = (i == 0 || i == FFT_LEN / 2) ? 0.0f :
                       real_out[FFT_LEN - i];
        rfft_mag[i] = sqrtf(re * re + im * im);
        printf("k=%3u: CFFT=%f  RFFT=%f\n", i, cmplx_mag[i], rfft_mag[i]);
    }
}
```

### 注意事项

- **支持长度**：32, 64, 128, 256, 512, 1024, 2048, 4096
- **输入**：`p` 是实数数组，长度为 `fftLen`
- **输出**：`pOut` 也是 `fftLen` 个元素，但采用压缩交错格式
- **IFFT 缩放**：反向变换后结果自动除以 `fftLen`（与 CFFT 不同，RFFT Fast 的 IFFT 自带缩放）
- **输出缓冲区**：`pOut` 必须与 `p` 不同（不允许原地运算）
- **性能**：对于实数输入，RFFT Fast 比等价 CFFT 快约 40%（参考数据：256 点 RFFT Fast = 17650 cycles，等价 CFFT = 29563 cycles）

### arm_rfft_fast_init_f32 返回值

| 返回值 | 含义 |
|--------|------|
| `ARM_MATH_SUCCESS` | 初始化成功 |
| `ARM_MATH_ARGUMENT_ERROR` | `fftLen` 不是支持的变换长度 |

---

## 5. arm_dct4_f32 — 离散余弦变换 IV 型

DCT Type-IV 基于 RFFT 和 CFFT（旧版 radix-4）实现，常用于 MPEG/AAC 音频编码和图像压缩。

### 原型

```c
arm_status arm_dct4_init_f32(
    arm_dct4_instance_f32 *S,
    arm_rfft_instance_f32 *S_RFFT,
    arm_cfft_radix4_instance_f32 *S_CFFT,
    uint16_t N,
    uint16_t Nby2,
    float32_t normalize);

void arm_dct4_f32(
    const arm_dct4_instance_f32 *S,
    float32_t *pState,
    float32_t *pInlineBuffer);
```

### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `S` | 输入/输出 | `arm_dct4_instance_f32*` | DCT4 实例 |
| `S_RFFT` | 输入 | `arm_rfft_instance_f32*` | RFFT 实例（需提前初始化） |
| `S_CFFT` | 输入 | `arm_cfft_radix4_instance_f32*` | CFFT radix-4 实例（需提前初始化） |
| `N` | 输入 | `uint16_t` | DCT4 长度 |
| `Nby2` | 输入 | `uint16_t` | 半长度（N/2） |
| `normalize` | 输入 | `float32_t` | 归一化因子，通常为 `sqrtf(2.0f / N)` |
| `pState` | 输入 | `float32_t*` | 状态缓冲区，长度为 `2 * N` |
| `pInlineBuffer` | 输入/输出 | `float32_t*` | 原地输入输出缓冲区，长度为 `N` |

### 数据类型变体

```c
void arm_dct4_q31(
    const arm_dct4_instance_q31 *S,
    q31_t *pState,
    q31_t *pInlineBuffer);

void arm_dct4_q15(
    const arm_dct4_instance_q15 *S,
    q15_t *pState,
    q15_t *pInlineBuffer);
```

### 示例代码

```c
#include "arm_math.h"
#include <stdio.h>
#include <math.h>

#define DCT4_N 256

void demo_dct4(void)
{
    arm_dct4_instance_f32 dct4;
    arm_rfft_instance_f32 rfft;
    arm_cfft_radix4_instance_f32 cfft;

    float32_t state[2 * DCT4_N];
    float32_t buffer[DCT4_N];
    uint32_t i;

    // 初始化 CFFT（radix-4 需要 N/2 = 128 点）
    arm_cfft_radix4_init_f32(&cfft, DCT4_N / 2, 0, 1);

    // 初始化 RFFT
    arm_rfft_init_f32(&rfft, &cfft, DCT4_N, 0, 1);

    // 初始化 DCT4
    float32_t norm = sqrtf(2.0f / DCT4_N);
    arm_dct4_init_f32(&dct4, &rfft, &cfft, DCT4_N, DCT4_N / 2, norm);

    // 构造输入（余弦波）
    for (i = 0; i < DCT4_N; i++) {
        buffer[i] = cosf(2.0f * PI * 5.0f * i / (float32_t)DCT4_N);
    }

    // 执行 DCT4（原地变换）
    arm_dct4_f32(&dct4, state, buffer);

    // buffer 中现在包含 DCT4 系数
    for (i = 0; i < 10; i++) {
        printf("DCT4[%3u] = %f\n", i, buffer[i]);
    }
}
```

### 注意事项

- **依赖旧版 API**：DCT4 内部使用 `arm_cfft_radix4_f32` 和 `arm_rfft_f32`（旧版），需预初始化这些实例
- **状态缓冲区**：`pState` 要求长度为 `2 * N`，由用户提供，供内部使用
- **原地运算**：`pInlineBuffer` 同时作为输入和输出，长度为 N
- **归一化因子**：通常取 `sqrt(2/N)`，正交 DCT-IV 的归一化常数。若需要能量保持，需注意缩放
- **实际应用**：MDCT（改进型离散余弦变换）的基础，在音频编码（AAC、MP3）中广泛使用

---

## 函数速查表

| 函数 | 输入→输出 | 推荐状态 | 说明 |
|------|----------|---------|------|
| `arm_cfft_f32` | 复数(2N) → 复数(2N) | **推荐** | 混合基 CFFT，预定义常量，最简使用 |
| `arm_cfft_radix4_f32` | 复数(2N) → 复数(2N) | 已废弃 | 需 init，仅支持 4 的幂长度 |
| `arm_cfft_radix2_f32` | 复数(2N) → 复数(2N) | 已废弃 | 需 init，支持 2 的幂长度 |
| `arm_rfft_fast_f32` | 实数(N) → 压缩复数(N) | **推荐** | RFFT Fast，初始化简便，性能最优 |
| `arm_rfft_f32` | 实数(N) → 复数(N) | 旧版 | 需预初始化 RFFT + CFFT 实例 |
| `arm_dct4_f32` | 实数(N) → 实数(N) | — | 基于旧版 RFFT/CFFT，用于音频编码 |

## 数据类型变体与长度支持

| 后缀 | 类型 | CFFT 支持长度 | RFFT Fast 支持长度 |
|------|------|:------------:|:-----------------:|
| `f32` | `float32_t` | 16~4096 | 32~4096 |
| `q31` | `q31_t` | 16~4096 | — |
| `q15` | `q15_t` | 16~4096 | — |

## 关键注意事项汇总

1. **CFFT 输出格式**：复数交错格式 `[Re0, Im0, Re1, Im1, ...]`，N 点 FFT 输出 2N 个元素
2. **IFFT 缩放**：`arm_cfft_f32` 的 IFFT **不自动除以 N**，需手动缩放；`arm_rfft_fast_f32` 的 RIFFT 自动除以 fftLen
3. **RFFT 输出解析**：压缩交错格式，正频率实部在前 N/2+1 个位置，虚部在后 N/2-1 个位置倒序排列
4. **原地限制**：CFFT 允许原地运算；RFFT Fast 不允许（`p` 和 `pOut` 必须不同）
5. **旧版 API 依赖链**：DCT4 → RFFT(旧版) → CFFT radix-4，初始化较繁琐
6. **性能（GD32F303 @ 120MHz）**：
   - `arm_cfft_f32` 256 点：29,563 cycles
   - `arm_rfft_fast_f32` 256 点：17,650 cycles (节省约 40%)
