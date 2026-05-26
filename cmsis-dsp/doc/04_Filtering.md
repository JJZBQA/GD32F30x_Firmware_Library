# 滤波函数 (Filtering Functions)

**CMSIS-DSP V1.6.0** — 约 55 个函数，覆盖 FIR / IIR / LMS 自适应 / 卷积 / 相关 / 插值抽取

---

## 1. 概述

滤波是 DSP 中最基础也最重要的操作。CMSIS-DSP 提供多种滤波器实现：

| 滤波器类型 | 特性 | 典型应用 |
|-----------|------|---------|
| **FIR** | 线性相位、无条件稳定、计算量大 | 低通/高通/带通滤波、音频处理 |
| **IIR Biquad** | 效率高（同等指标阶数低）、可能有稳定性问题 | 音频均衡器、电源纹波滤除 |
| **LMS 自适应** | 系数自动调整、跟踪信号变化 | 系统辨识、噪声对消、回声消除 |
| **Lattice** | 数值特性好、适合自适应 | 语音编码、通道均衡 |

所有滤波器均采用 **实例结构体（Instance）** 模式：先初始化结构体，再反复调用处理函数。

---

## 2. 数据结构说明

### arm_fir_instance_f32

```c
typedef struct {
    uint16_t      numTaps;   // 滤波器阶数（系数个数）
    float32_t    *pState;    // 状态缓冲区，大小 numTaps + blockSize - 1
    const float32_t *pCoeffs; // 系数数组，大小 numTaps
} arm_fir_instance_f32;
```

Q31/Q15/Q7 变体结构相同，仅数据类型不同。

### arm_biquad_casd_df1_inst_f32 (Biquad DF1)

```c
typedef struct {
    uint32_t      numStages;  // 二阶节个数（总阶数 = 2 * numStages）
    float32_t    *pState;     // 状态缓冲区，大小 4 * numStages
    const float32_t *pCoeffs; // 系数数组，大小 5 * numStages
} arm_biquad_casd_df1_inst_f32;
```

### arm_lms_instance_f32

```c
typedef struct {
    uint16_t      numTaps;   // 系数个数
    float32_t    *pState;    // 状态缓冲区，大小 numTaps + blockSize - 1
    float32_t    *pCoeffs;   // 系数数组，大小 numTaps
    float32_t     mu;        // 步长因子
} arm_lms_instance_f32;
```

### 状态缓冲区使用规则

所有滤波器的状态缓冲区**必须由用户分配**，且**不能位于栈上（太小）**。状态缓冲区用于保存历史样本，使滤波器能跨块处理数据。大小公式见各函数说明。每次调用处理函数时，状态缓冲区自动更新，用户无需手动维护。

---

## 3. FIR 滤波器

### arm_fir_init_f32 / arm_fir_f32

标准 FIR 滤波器实现：`y[n] = Σ(h[k] · x[n-k])`，直接 I 型结构。

#### 原型

```c
void arm_fir_init_f32(
    arm_fir_instance_f32 *S,
    uint16_t numTaps,
    const float32_t *pCoeffs,
    float32_t *pState,
    uint32_t blockSize);

void arm_fir_f32(
    const arm_fir_instance_f32 *S,
    const float32_t *pSrc,
    float32_t *pDst,
    uint32_t blockSize);
```

#### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `S` | in/out | `arm_fir_instance_f32*` | FIR 实例指针 |
| `numTaps` | in | `uint16_t` | 滤波器系数个数（阶数） |
| `pCoeffs` | in | `const float32_t*` | 系数数组，长度 numTaps |
| `pState` | in | `float32_t*` | 状态缓冲区，长度 numTaps + blockSize - 1 |
| `blockSize` | in | `uint32_t` | 每批处理的样本数 |
| `pSrc` | in | `const float32_t*` | 输入信号数组，长度 blockSize |
| `pDst` | out | `float32_t*` | 输出信号数组，长度 blockSize |

#### 返回值

`arm_fir_init_f32` 无返回值。`arm_fir_f32` 无返回值。

#### 示例代码：16 阶低通 FIR 滤波器

```c
#include "arm_math.h"
#include <stdio.h>

#define NUM_TAPS    16
#define BLOCK_SIZE  32

// 使用 MATLAB/Octave fir1(15, 0.25) 设计的 Hamming 窗低通系数
// 归一化截止频率 0.25（对应 fs/4）
const float32_t firCoeffs[NUM_TAPS] = {
    -0.0013f, -0.0028f,  0.0056f,  0.0202f,
     0.0257f,  0.0085f, -0.0255f, -0.0429f,
     0.0105f,  0.0984f,  0.1781f,  0.2006f,
     0.1498f,  0.0657f,  0.0101f, -0.0018f
};

int main(void) {
    arm_fir_instance_f32 fir;
    static float32_t firState[NUM_TAPS + BLOCK_SIZE - 1];
    float32_t input[BLOCK_SIZE];
    float32_t output[BLOCK_SIZE];
    uint32_t i;

    // 产生测试信号：100Hz + 300Hz 混合，假设 fs=1000Hz
    for (i = 0; i < BLOCK_SIZE; i++) {
        float32_t t = (float32_t)i / 1000.0f;
        input[i] = arm_sin_f32(2.0f * PI * 100.0f * t)
                 + arm_sin_f32(2.0f * PI * 300.0f * t);
    }

    arm_fir_init_f32(&fir, NUM_TAPS, firCoeffs, firState, BLOCK_SIZE);

    // 处理数据块（可反复调用）
    arm_fir_f32(&fir, input, output, BLOCK_SIZE);

    // output 中 300Hz 分量被衰减（> 250Hz 截止）
    for (i = 0; i < BLOCK_SIZE; i++) {
        printf("output[%u] = %f\n", i, output[i]);
    }

    while(1); // 嵌入式程序惯例
}
```

#### 注意事项

- **状态缓冲区大小** = `numTaps + blockSize - 1`，必须使用全局或静态分配（堆），不能放在函数栈内。
- `init` 函数会**清零**状态缓冲区的前 `numTaps + blockSize - 1` 个元素。
- 系数数组 `pCoeffs` 在初始化后**不应修改**，除非重新初始化。
- `blockSize` 可任意选择，较大值（如 32/64/128）能摊薄函数调用开销。

---

### arm_fir_init_q31 / arm_fir_init_q15 / arm_fir_init_q7

定点 FIR 初始化与 f32 原型完全一致，仅数据类型不同：

```c
arm_status arm_fir_init_q31(arm_fir_instance_q31 *S, uint16_t numTaps,
    const q31_t *pCoeffs, q31_t *pState, uint32_t blockSize);

arm_status arm_fir_init_q15(arm_fir_instance_q15 *S, uint16_t numTaps,
    const q15_t *pCoeffs, q15_t *pState, uint32_t blockSize);

void arm_fir_init_q7(arm_fir_instance_q7 *S, uint16_t numTaps,
    const q7_t *pCoeffs, q7_t *pState, uint32_t blockSize);
```

- **q31** 返回 `arm_status`，q15 返回 `arm_status`（检查 numTaps 是否合法），q7 无返回值。
- q15 要求 `numTaps` 必须为偶数且 ≥ 4（用于 SIMD 优化）。
- 定点版本**系数必须缩放至 Q 格式**，输出自动饱和。

---

### arm_fir_fast_q15 / arm_fir_fast_q31

快速 FIR 版本，仅用于 Cortex-M3/M4：

```c
void arm_fir_fast_q15(const arm_fir_instance_q15 *S,
    const q15_t *pSrc, q15_t *pDst, uint32_t blockSize);

void arm_fir_fast_q31(const arm_fir_instance_q31 *S,
    const q31_t *pSrc, q31_t *pDst, uint32_t blockSize);
```

- 利用 **SIMD** 指令同时处理两个 16 位或 32 位数据。
- 比普通版本快约 1.5–2 倍，但精度略低（q15 fast 版本内部不饱和）。
- 要求 `numTaps` 为偶数。
- 初始化函数共用 `arm_fir_init_q15` / `arm_fir_init_q31`。

---

## 4. IIR Biquad 滤波器

### arm_biquad_cascade_df1_init_f32 / arm_biquad_cascade_df1_f32

Direct Form I（直接 I 型）转置结构，二阶节级联。

#### 系数排列

每级 5 个系数，按 `{b0, b1, b2, a1, a2}` 排列（a0 隐含为 1）：

```
y[n] = b0·x[n] + b1·x[n-1] + b2·x[n-2] - a1·y[n-1] - a2·y[n-2]
```

系数数组总长度 = `5 * numStages`。

#### 原型

```c
void arm_biquad_cascade_df1_init_f32(
    arm_biquad_casd_df1_inst_f32 *S,
    uint8_t numStages,
    const float32_t *pCoeffs,
    float32_t *pState);

void arm_biquad_cascade_df1_f32(
    const arm_biquad_casd_df1_inst_f32 *S,
    const float32_t *pSrc,
    float32_t *pDst,
    uint32_t blockSize);
```

#### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `S` | in/out | `arm_biquad_casd_df1_inst_f32*` | Biquad 实例 |
| `numStages` | in | `uint8_t` | 二阶节个数，总阶数 = 2×numStages |
| `pCoeffs` | in | `const float32_t*` | 系数数组，长度 5×numStages |
| `pState` | in | `float32_t*` | 状态缓冲区，长度 4×numStages |
| `pSrc` | in | `const float32_t*` | 输入数组，长度 blockSize |
| `pDst` | out | `float32_t*` | 输出数组，长度 blockSize |
| `blockSize` | in | `uint32_t` | 每批处理的样本数 |

#### 示例代码：2 阶 Butterworth 低通滤波器

```c
#include "arm_math.h"

#define NUM_STAGES  1  // 2 阶 Butterworth

// fs=1000Hz, fc=50Hz 的 Butterworth LPF 系数
// 使用双线性变换法设计
const float32_t biquadCoeffs[5 * NUM_STAGES] = {
    0.0201f, 0.0402f, 0.0201f,   // b0, b1, b2
   -1.5610f, 0.6414f              // -a1, -a2（注意符号：实际 a1=1.5610, a2=-0.6414）
};

void demo_biquad(void) {
    arm_biquad_casd_df1_inst_f32 biquad;
    static float32_t biquadState[4 * NUM_STAGES];
    float32_t input[64];
    float32_t output[64];
    uint32_t i;

    for (i = 0; i < 64; i++)
        input[i] = arm_sin_f32(2.0f * PI * 10.0f * i / 1000.0f)
                 + arm_sin_f32(2.0f * PI * 200.0f * i / 1000.0f);

    arm_biquad_cascade_df1_init_f32(&biquad, NUM_STAGES,
        biquadCoeffs, biquadState);

    arm_biquad_cascade_df1_f32(&biquad, input, output, 64);

    // 200Hz 分量被大幅衰减
}
```

#### 注意事项

- 状态缓冲区大小 = `4 * numStages`，每个二阶节有 4 个状态变量（x[n-1], x[n-2], y[n-1], y[n-2]）。
- 系数中的 a1、a2 在 CMSIS-DSP 中存储为**负值**（即系数数组中为 `-a1, -a2`）。
- IIR 可能存在稳定性问题，设计后应验证极点在单位圆内。

---

### arm_biquad_cascade_df2T_f32

转置直接 II 型（Transposed Direct Form II），状态变量更少、延迟更小。

```c
void arm_biquad_cascade_df2T_init_f32(
    arm_biquad_cascade_df2T_instance_f32 *S,
    uint8_t numStages,
    const float32_t *pCoeffs,
    float32_t *pState);

void arm_biquad_cascade_df2T_f32(
    const arm_biquad_cascade_df2T_instance_f32 *S,
    const float32_t *pSrc,
    float32_t *pDst,
    uint32_t blockSize);
```

**与 DF1 的区别**：
- 状态缓冲区只需 `2 * numStages` 个元素（而非 4×）。
- 单样本延迟更小，适合对延迟敏感的实时应用。
- 计算量相同，但数值精度略低于 DF1。

---

### arm_biquad_cas_df1_32x64_q31

高精度 Q31 定点 Biquad：使用 64 位累加器保存中间结果。

```c
void arm_biquad_cas_df1_32x64_init_q31(
    arm_biquad_cas_df1_32x64_ins_q31 *S,
    uint8_t numStages,
    const q31_t *pCoeffs,
    q63_t *pState,
    uint8_t postShift);

void arm_biquad_cas_df1_32x64_q31(
    const arm_biquad_cas_df1_32x64_ins_q31 *S,
    q31_t *pSrc,
    q31_t *pDst,
    uint32_t blockSize);
```

- 输入输出仍是 Q31（32 位），但内部乘积累加到 `q63_t`（64 位），再经 `postShift` 右移后输出。
- `pState` 类型为 `q63_t*`，长度 `4 * numStages`。
- 适合对精度要求极高的定点应用（如专业音频）。

---

## 5. LMS 自适应滤波器

### arm_lms_init_f32 / arm_lms_f32

最小均方（Least Mean Square）自适应滤波器。系数根据误差信号自动调整，跟踪未知系统。

LMS 更新公式：`w[n+1] = w[n] + 2·µ·e[n]·x[n]`

#### 原型

```c
void arm_lms_init_f32(
    arm_lms_instance_f32 *S,
    uint16_t numTaps,
    float32_t *pCoeffs,
    float32_t *pState,
    float32_t mu,
    uint32_t blockSize);

void arm_lms_f32(
    const arm_lms_instance_f32 *S,
    const float32_t *pSrc,
    float32_t *pRef,
    float32_t *pOut,
    float32_t *pErr,
    uint32_t blockSize);
```

#### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `S` | in/out | `arm_lms_instance_f32*` | LMS 实例 |
| `numTaps` | in | `uint16_t` | 自适应 FIR 系数个数 |
| `pCoeffs` | in | `float32_t*` | 系数数组（会被修改！） |
| `pState` | in | `float32_t*` | 状态缓冲区 |
| `mu` | in | `float32_t` | 步长因子 |
| `blockSize` | in | `uint32_t` | 每批样本数 |
| `pSrc` | in | `const float32_t*` | 输入信号 |
| `pRef` | in | `const float32_t*` | 期望信号（参考信号） |
| `pOut` | out | `float32_t*` | 实际输出 |
| `pErr` | out | `float32_t*` | 误差信号 = pRef - pOut |

#### 示例代码：系统辨识

```c
#include "arm_math.h"

#define LMS_TAPS    32
#define LMS_BLOCK   64

// 未知系统的脉冲响应（待辨识）
const float32_t unknownSys[LMS_TAPS] = {
    0.1f, 0.2f, 0.3f, 0.4f, 0.5f, 0.4f, 0.3f, 0.2f, 0.1f,
    0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
    0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
    0.0f, 0.0f, 0.0f, 0.0f, 0.0f
};

void demo_lms_identify(void) {
    arm_lms_instance_f32 lms;
    static float32_t lmsState[LMS_TAPS + LMS_BLOCK - 1];
    static float32_t lmsCoeffs[LMS_TAPS];  // 自适应系数，初始全零
    float32_t input[LMS_BLOCK];
    float32_t ref[LMS_BLOCK];
    float32_t out[LMS_BLOCK];
    float32_t err[LMS_BLOCK];
    uint32_t i;

    // 白噪声激励
    for (i = 0; i < LMS_BLOCK; i++)
        input[i] = (float32_t)((int32_t)rand() % 2000 - 1000) / 1000.0f;

    // 经过未知系统的输出作为期望信号
    // 此处为简化，直接使用 FIR 替代（实际应由目标系统产生）
    arm_fir_instance_f32 unknownFir;
    static float32_t unknownState[LMS_TAPS + LMS_BLOCK - 1];
    arm_fir_init_f32(&unknownFir, LMS_TAPS, unknownSys, unknownState, LMS_BLOCK);
    arm_fir_f32(&unknownFir, input, ref, LMS_BLOCK);

    // 初始化 LMS（mu 值的选择很关键）
    arm_lms_init_f32(&lms, LMS_TAPS, lmsCoeffs, lmsState, 0.01f, LMS_BLOCK);

    // 多次迭代使系数收敛
    for (int iter = 0; iter < 100; iter++) {
        arm_lms_f32(&lms, input, ref, out, err, LMS_BLOCK);
    }

    // 收敛后 lmsCoeffs 应接近 unknownSys
}
```

#### 注意事项

- `pCoeffs` 在 LMS 处理中**会被修改**——这是正常的自适应行为。
- 初始系数通常全零。
- **mu 的选择**：为保证收敛，需满足 `0 < mu < 1 / (numTaps · signal_power)`。
  - mu 太小：收敛慢。
  - mu 太大：发散。
  - 经验值：`mu ≈ 0.01 ~ 0.1 / (numTaps · signal_power)`。

---

### arm_lms_norm_f32

归一化 LMS（Normalized LMS），自动根据输入信号能量调整步长。

```c
void arm_lms_norm_init_f32(
    arm_lms_norm_instance_f32 *S,
    uint16_t numTaps,
    float32_t *pCoeffs,
    float32_t *pState,
    float32_t mu,
    uint32_t blockSize);

void arm_lms_norm_f32(
    arm_lms_norm_instance_f32 *S,
    const float32_t *pSrc,
    float32_t *pRef,
    float32_t *pOut,
    float32_t *pErr,
    uint32_t blockSize);
```

**与标准 LMS 的区别**：
- 步长除以 `||x[n]||² + ε`（输入信号能量），对信号幅值不敏感。
- 更稳定，mu 的选择范围更宽（0 < mu < 2 即可保证收敛）。
- 适合输入信号动态范围大的场景。

---

## 6. FIR 抽取/插值滤波器

### arm_fir_decimate_init_f32 / arm_fir_decimate_f32

M 倍抽取器：先 FIR 抗混叠滤波，再每 M 个样本保留一个。

```c
arm_status arm_fir_decimate_init_f32(
    arm_fir_decimate_instance_f32 *S,
    uint16_t numTaps,
    uint8_t M,
    const float32_t *pCoeffs,
    float32_t *pState,
    uint32_t blockSize);

void arm_fir_decimate_f32(
    const arm_fir_decimate_instance_f32 *S,
    const float32_t *pSrc,
    float32_t *pDst,
    uint32_t blockSize);
```

- `M` = 抽取因子。输出样本数 = `blockSize / M`（必须是整数）。
- `blockSize` 必须是 `M` 的倍数，否则 `init` 返回 `ARM_MATH_LENGTH_ERROR`。
- 系数应设计为低通滤波器，截止频率 ≤ fs/(2M) 防止混叠。

**示例：2:1 抽取**

```c
#define DECIM_M     2
#define DECIM_TAPS  16

arm_fir_decimate_instance_f32 decim;
static float32_t decimState[DECIM_TAPS + 64 - 1];

arm_fir_decimate_init_f32(&decim, DECIM_TAPS, DECIM_M,
    firCoeffs, decimState, 64);

// 64 个输入 → 32 个输出
arm_fir_decimate_f32(&decim, input, output, 64);
```

---

### arm_fir_interpolate_init_f32 / arm_fir_interpolate_f32

L 倍插值器：先每 L 个样本插 0，再进行低通滤波。

```c
arm_status arm_fir_interpolate_init_f32(
    arm_fir_interpolate_instance_f32 *S,
    uint8_t L,
    uint16_t numTaps,
    const float32_t *pCoeffs,
    float32_t *pState,
    uint32_t blockSize);

void arm_fir_interpolate_f32(
    const arm_fir_interpolate_instance_f32 *S,
    const float32_t *pSrc,
    float32_t *pDst,
    uint32_t blockSize);
```

- `L` = 插值因子。输出样本数 = `blockSize * L`。
- `numTaps` 必须是 `L` 的倍数。
- 系数长度为 `L * phaseLength`，采用多相（polyphase）滤波器结构实现高效计算。

---

## 7. FIR Lattice / IIR Lattice

### arm_fir_lattice_*

格型 FIR 滤波器，系数为反射系数（k 参数），适合自适应和语音编码。

```c
void arm_fir_lattice_init_f32(
    arm_fir_lattice_instance_f32 *S,
    uint16_t numStages,
    const float32_t *pCoeffs,
    float32_t *pState);

void arm_fir_lattice_f32(
    const arm_fir_lattice_instance_f32 *S,
    const float32_t *pSrc,
    float32_t *pDst,
    uint32_t blockSize);
```

- `numStages` = 格型级数（等于直接 FIR 阶数）。
- `pState` 长度 = `numStages`。
- 有 Q31/Q15 变体。

### arm_iir_lattice_*

格型 IIR 滤波器，由反射系数（`pkCoeffs`）和阶梯系数（`pvCoeffs`）共同定义。

```c
void arm_iir_lattice_init_f32(
    arm_iir_lattice_instance_f32 *S,
    uint16_t numStages,
    float32_t *pkCoeffs,
    float32_t *pvCoeffs,
    float32_t *pState,
    uint32_t blockSize);

void arm_iir_lattice_f32(
    const arm_iir_lattice_instance_f32 *S,
    const float32_t *pSrc,
    float32_t *pDst,
    uint32_t blockSize);
```

- `pkCoeffs` 长度 = `numStages`，`pvCoeffs` 长度 = `numStages + 1`。
- 数值特性优于直接型 IIR，但对系数不敏感的场合推荐使用 Biquad。

---

## 8. 稀疏 FIR

用于系数中**大部分为零**的特殊滤波器，跳过零系数乘法以提高效率。

```c
void arm_fir_sparse_init_f32(
    arm_fir_sparse_instance_f32 *S,
    uint16_t numTaps,
    const float32_t *pCoeffs,
    float32_t *pState,
    int32_t *pTapDelay,
    uint16_t maxDelay,
    uint32_t blockSize);

void arm_fir_sparse_f32(
    arm_fir_sparse_instance_f32 *S,
    const float32_t *pSrc,
    float32_t *pDst,
    float32_t *pScratchIn,
    uint32_t blockSize);
```

- `pTapDelay` 数组长度为 `numTaps`，指定每个非零系数的延迟偏移。
- `maxDelay` = `pTapDelay` 中的最大值。
- 当滤波器非零系数占比 < 30% 时，稀疏 FIR 比普通 FIR 更快。
- 有 Q31/Q15/Q7 变体。

---

## 9. 卷积

### arm_conv_f32

标准卷积运算：`y[n] = Σ(x[k] · h[n-k])`，输出长度 = `srcALen + srcBLen - 1`。

```c
void arm_conv_f32(
    const float32_t *pSrcA,
    uint32_t srcALen,
    const float32_t *pSrcB,
    uint32_t srcBLen,
    float32_t *pDst);
```

#### 参数

| 参数 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `pSrcA` | in | `const float32_t*` | 序列 A |
| `srcALen` | in | `uint32_t` | A 的长度 |
| `pSrcB` | in | `const float32_t*` | 序列 B |
| `srcBLen` | in | `uint32_t` | B 的长度 |
| `pDst` | out | `float32_t*` | 输出数组，长度 srcALen + srcBLen - 1 |

#### 示例代码

```c
float32_t a[4] = {1.0f, 2.0f, 3.0f, 4.0f};
float32_t b[3] = {1.0f, 1.0f, 1.0f};
float32_t c[6];  // 4 + 3 - 1 = 6

arm_conv_f32(a, 4, b, 3, c);
// c = {1, 3, 6, 9, 7, 4}
// c[2] = a[0]*b[2] + a[1]*b[1] + a[2]*b[0] = 1+2+3 = 6
```

#### 注意事项

- 输出数组不能与输入重叠（不支持原地运算）。
- 卷积结果长度固定，用户需确保 `pDst` 有足够空间。
- 有 `arm_conv_q31`、`arm_conv_q15`、`arm_conv_q7` 定点变体。

---

### arm_conv_fast_q15 / arm_conv_fast_q31

利用 SIMD 指令加速的快速卷积版本：

```c
void arm_conv_fast_q15(
    const q15_t *pSrcA, uint32_t srcALen,
    const q15_t *pSrcB, uint32_t srcBLen,
    q15_t *pDst);

void arm_conv_fast_q31(
    const q31_t *pSrcA, uint32_t srcALen,
    const q31_t *pSrcB, uint32_t srcBLen,
    q31_t *pDst);
```

- 仅 Cortex-M3/M4 可用。
- 比普通版本快但可能缺少饱和保护（fast_q15 不饱和）。

---

## 10. 部分卷积

### arm_conv_partial_f32

只计算卷积输出中指定范围的部分点，减少不必要计算。

```c
arm_status arm_conv_partial_f32(
    const float32_t *pSrcA, uint32_t srcALen,
    const float32_t *pSrcB, uint32_t srcBLen,
    float32_t *pDst,
    uint32_t firstIndex,
    uint32_t numPoints);
```

- `firstIndex`：起始输出索引（0 对应 `y[0]`）。
- `numPoints`：要计算的输出点个数。
- 返回值：`ARM_MATH_SUCCESS` 或 `ARM_MATH_ARGUMENT_ERROR`（索引超出 `[0, srcALen+srcBLen-2]`）。
- 有 Q31/Q15/Q7 变体。

---

## 11. 相关

### arm_correlate_f32

互相关运算：`y[n] = Σ(x[k] · h[n+k])`，与卷积的区别在于核不翻转。

```c
void arm_correlate_f32(
    const float32_t *pSrcA,
    uint32_t srcALen,
    const float32_t *pSrcB,
    uint32_t srcBLen,
    float32_t *pDst);
```

- 输出长度 = `2 * max(srcALen, srcBLen) - 1`。
- `pDst[srcALen - 1]`（当 `srcALen ≤ srcBLen`）对应零偏移的相关值。
- 用于信号匹配、模式识别、雷达/声纳脉冲压缩。

```c
// 模板匹配示例
float32_t signal[10] = {0,0,0,1,1,0,0,0,0,0};
float32_t template[3] = {1,1,0};
float32_t result[12];  // 2*10 - 1 = 19? no, 2*max(10,3)-1 = 19
// 实际上输出长度 = 2*max(srcALen,srcBLen)-1

arm_correlate_f32(signal, 10, template, 3, result);
// result[9] 处出现峰值（对应模板在信号中的位置）
```

有 `arm_correlate_q31`、`arm_correlate_fast_q15`、`arm_correlate_fast_q31`、`arm_correlate_q15`、`arm_correlate_q7` 变体。

---

## 函数速查表

| 分类 | 核心函数 | 变体 | 说明 |
|------|---------|------|------|
| **FIR** | `arm_fir_f32` | q31/q15/q7, fast_q15/fast_q31 | 最常用的标准 FIR |
| **Biquad DF1** | `arm_biquad_cascade_df1_f32` | q31/q15, fast | IIR 滤波首选 |
| **Biquad DF2T** | `arm_biquad_cascade_df2T_f32` | f64, stereo | 转置结构，状态少 |
| **Biquad 32x64** | `arm_biquad_cas_df1_32x64_q31` | — | 高精度定点 |
| **LMS** | `arm_lms_f32` | q31/q15 | 标准自适应滤波器 |
| **LMS 归一化** | `arm_lms_norm_f32` | q31/q15 | 自动步长调整 |
| **抽取** | `arm_fir_decimate_f32` | q31/q15 | 降低采样率 |
| **插值** | `arm_fir_interpolate_f32` | q31/q15 | 提高采样率 |
| **FIR Lattice** | `arm_fir_lattice_f32` | q31/q15 | 格型结构 |
| **IIR Lattice** | `arm_iir_lattice_f32` | q31/q15 | 格型 IIR |
| **稀疏 FIR** | `arm_fir_sparse_f32` | q31/q15/q7 | 系数稀疏时高效 |
| **卷积** | `arm_conv_f32` | q31/q15/q7, fast | 全卷积 |
| **部分卷积** | `arm_conv_partial_f32` | q31/q15/q7, fast | 部分范围卷积 |
| **互相关** | `arm_correlate_f32` | q31/q15/q7, fast | 信号匹配检测 |
