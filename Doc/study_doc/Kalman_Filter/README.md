# 卡尔曼滤波与扩展卡尔曼滤波 — 从零开始到传感器融合

> **面向嵌入式工程师的实践学习课程**
>
> **贯穿始终的示例：** BMI323（6轴IMU） + BMP280（气压计）多传感器融合测量相对高度
>
> **目标平台：** GD32F303CBT6（ARM Cortex-M4F，128KB Flash，32KB SRAM）
>
> **编程语言：** C（裸机），附带Python仿真脚本用于可视化

---

## 为什么要学习这门课程？

如果您是**嵌入式软件工程师**，并且希望：

- 理解卡尔曼滤波器**实际在做什么**（不仅仅是复制粘贴公式）
- 通过**实际硬件上运行的C代码**来学习
- 亲眼见证传感器融合的魅力：**加速度计 + 陀螺仪 + 气压计协同工作**
- 建立对**状态估计、协方差和不确定性**的直觉理解

...那么这门课程就是为您准备的。每一个方程都与真实的传感器数据和C代码紧密相连。

---

## 示例：BMI323 + BMP280 高度融合

```mermaid
graph TB
    subgraph Hardware["硬件平台：GD32F303CBT6"]
        SPI["SPI0<br/>PA4-CS PA5-SCK<br/>PA6-MISO PA7-MOSI"] --> BMI["BMI323<br/>6轴IMU<br/>加速度计 + 陀螺仪"]
        I2C["I2C0<br/>PB6-SCL PB7-SDA<br/>400kHz"] --> BMP["BMP280<br/>气压计<br/>+ 温度"]
        UART["USART0<br/>PA9-TX PA10-RX<br/>115200 8N1"] --> PC["PC终端<br/>串口监视器"]
    end

    subgraph Sensors["传感器特性"]
        B1["BMP280：绝对高度参考<br/>✅ 长期准确<br/>❌ 响应慢（~20Hz）<br/>❌ ±1.5m噪声<br/>❌ 受天气漂移影响"]
        B2["BMI323 加速度计：垂直加速度<br/>✅ 快速响应（~200Hz）<br/>✅ 低噪声<br/>❌ 双重积分漂移<br/>❌ 倾斜时受重力耦合影响"]
        B3["BMI323 陀螺仪：角速度<br/>✅ 测量倾斜变化<br/>❌ 随时间积分漂移"]
    end

    B1 --> Fusion["卡尔曼滤波融合引擎"]
    B2 --> Fusion
    B3 --> Fusion
    Fusion --> Output["最优高度估计<br/>快速 + 准确 + 稳定"]
```

**问题：** 我们需要尽可能准确且快速地知道相对高度（从起点的高度变化）。

- **仅用BMP280：** 气压计给出绝对高度，但响应慢且有噪声。无法跟踪快速的高度变化。
- **仅用BMI323加速度计：** 对加速度双重积分得到高度，但会在几秒内严重漂移。
- **解决方案：** 卡尔曼滤波器将两者融合——BMP280校正长期漂移，加速度计提供快速响应。

---

## 学习路线图

```mermaid
flowchart LR
    A["阶段0<br/>数学基础"] --> B["阶段1<br/>一维标量<br/>卡尔曼滤波"]
    B --> C["阶段2<br/>二维矩阵<br/>卡尔曼滤波"]
    C --> D["阶段3<br/>KF +<br/>控制输入"]
    D --> E["阶段4<br/>扩展<br/>卡尔曼滤波"]
    E --> F["阶段5<br/>完整传感器<br/>融合系统"]

    A -.- A1["高斯分布、矩阵<br/>雅可比矩阵、状态空间"]
    B -.- B1["BMP280平滑<br/>1个状态：高度<br/>标量方程"]
    C -.- C1["BMP280高度+速度<br/>2个状态：h, v<br/>矩阵 A, H, P"]
    D -.- D1["+BMI323加速度计<br/>控制矩阵 B<br/>垂直加速度作为输入"]
    E -.- E1["+BMI323陀螺仪<br/>姿态估计<br/>雅可比矩阵、非线性"]
    F -.- F1["所有传感器融合<br/>高度 + 速度 + 姿态<br/>生产级代码"]
```

### 阶段0 — 数学基础
复习必要的数学知识：高斯分布、矩阵运算、协方差、雅可比矩阵。只包含您需要的内容，不多也不少。

### 阶段1 — 一维标量卡尔曼滤波
从最简单的形式开始：一个状态变量（高度），一个测量值（BMP280）。没有矩阵的五条KF方程。**这些代码已经存在于 `IMU/altitude.c` 中**。

### 阶段2 — 二维矩阵卡尔曼滤波
添加速度作为第二个状态。现在您将看到矩阵 `A`、`H`、`P` 的实际作用。即使您只测量高度，KF也能"推断"出速度。

### 阶段3 — 带控制输入的卡尔曼滤波
接入BMI323加速度计。通过矩阵 `B`，垂直加速度成为**控制输入** `u`。传感器融合真正从这里开始。

### 阶段4 — 扩展卡尔曼滤波（姿态估计）
使用陀螺仪估计横滚/俯仰角。这个系统是**非线性**的（三角函数），因此需要带雅可比线性化的EKF。

### 阶段5 — 完整多传感器融合系统
整合所有组件：EKF估计姿态 → 将加速度投影到世界坐标系 → KF与BMP280高度融合。在您的MCU上运行的生产级传感器融合。

---

## 文档索引

| 文件 | 阶段 | 标题 | 关键概念 |
|------|------|------|----------|
| `00-math-prerequisites.md` | 0 | 数学基础 | 高斯分布、矩阵、协方差、雅可比矩阵、状态空间 |
| `01-scalar-kalman-filter-bmp280.md` | 1 | 一维标量卡尔曼滤波 | BMP280平滑、5条方程（标量）、Q/R调参 |
| `02-matrix-kalman-filter-2d.md` | 2 | 二维矩阵卡尔曼滤波 | 高度+速度、A/H/P矩阵、2×2手工运算 |
| `03-kalman-filter-with-control-input.md` | 3 | 带控制输入的KF | BMI323加速度计、B矩阵、垂直加速度融合 |
| `04-extended-kalman-filter-attitude.md` | 4 | 扩展卡尔曼滤波 | 陀螺仪+加速度计姿态、雅可比矩阵、非线性系统 |
| `05-full-sensor-fusion-system.md` | 5 | 完整传感器融合 | 级联EKF+KF、完整高度估计 |
| `appendix-a-linear-algebra-quick-ref.md` | — | 线性代数快速参考 | 矩阵运算、协方差椭圆、雅可比模式 |
| `appendix-b-bmi323-bmp280-reference.md` | — | 传感器参考 | 寄存器映射、I2C/SPI时序、高度公式 |
| `appendix-c-complete-code-listings.md` | — | 完整代码清单 | 所有C源文件、Keil项目修改 |

---

## 如何使用本课程

### 先决条件检查

开始之前，请确保您熟悉以下内容：

| 主题 | 所需水平 | 在哪里复习 |
|------|----------|------------|
| 均值和方差 | 理解 μ、σ² | §0.1 数学基础 |
| 正态分布钟形曲线 | 视觉识别 | §0.1 数学基础 |
| 矩阵乘法 | 2×2矩阵手工计算 | §0.2 数学基础 |
| 矩阵转置 | 行 ↔ 列互换 | §0.2 数学基础 |
| 导数 (df/dx) | 基本理解 | §0.4 数学基础 |
| C语言编程 | 读写结构体、浮点数 | — |

### 学习流程

```mermaid
flowchart TD
    Start["从阶段0开始<br/>或如果数学基础扎实<br/>可直接跳到阶段1"] --> Read["阅读章节<br/>跟随Mermaid图表"]

    Read --> Derive["研究方程<br/>理解每一项的<br/>物理意义"]

    Derive --> Code["阅读C代码<br/>将代码行 ↔ 方程对应"]

    Code --> Sim{"想在MCU之前<br/>进行仿真吗？"}

    Sim -->|"是"| Py["运行Python仿真<br/>可视化数据流"]
    Sim -->|"否"| MCU["编译并烧录到MCU<br/>观察串口输出"]

    Py --> MCU

    MCU --> Exp["运行实验<br/>观察原始数据与滤波数据的对比"]

    Exp --> Next{"准备好进入<br/>下一阶段了吗？"}
    Next -->|"是"| Read
    Next -->|"否，重新阅读"| Derive
```

### 阅读规范

所有文档中：

- **粗体**术语是首次引入的关键概念
- `等宽字体`表示代码、变量名或寄存器值
- 方程使用标准数学符号
- Mermaid图表提供直观理解——在深入方程之前先研究它们
- 代码片段直接取自项目中的 `IMU/` 目录

---

## 硬件与软件设置

### 硬件

| 组件 | 连接 | 接口 | 地址 / 引脚 |
|------|------|------|--------------|
| GD32F303CBT6 | — | ARM Cortex-M4F @ 108MHz | — |
| BMP280 | I2C0 | 400kHz 快速模式 | 0x76（7位地址） |
| BMI323 | SPI0 | ~4.5MHz，模式0 | PA4(CS)、PA5(SCK)、PA6(MISO)、PA7(MOSI) |
| USB-UART | USART0 | 115200 8N1 | PA9(TX)、PA10(RX) |
| LED | GPIO PC13 | 高电平有效 | — |

### 软件

| 组件 | 详情 |
|------|------|
| IDE | Keil MDK v5（ARM Compiler V6.22） |
| 项目文件 | `IMU/Keil5_project/Project.uvprojx` |
| 目标 | `GD32F30X_HD` |
| 宏定义 | `USE_STDPERIPH_DRIVER`、`GD32F30X_HD`、`ARM_MATH_CM4`、`__TARGET_FPU_VFP` |
| DSP库 | `cmsis-dsp/arm_cortexM4lf_math.lib` |
| 串口终端 | 任意串口监视器（PuTTY、Tera Term等），115200 8N1 |

### 快速构建与烧录

```powershell
# 构建
D:SoftWareMDKUV4UV4.exe -b "IMUKeil5_projectProject.uvprojx" -j0 -t GD32F30X_HD

# 烧录
pyocd flash -t gd32f303cb "IMUKeil5_projectoutputProject.hex"

# 串口监视器
# 连接至 COM8 @ 115200 8N1
```

---

## 您将获得的关键洞见

完成本课程后，您将理解：

1. **为什么卡尔曼滤波器是最优的**——它不是魔法，而是基于高斯分布的贝叶斯推断
2. **如何解读协方差矩阵**——不确定性椭圆告诉您KF"知道"什么和"不知道"什么
3. **如何调参 Q 和 R**——这些是仅有的两个旋钮；其他一切都是推导出来的
4. **KF何时失效以及何时需要EKF**——当您看到 `sin()`、`atan2()` 或任何非线性时
5. **如何设计多传感器融合系统**——传感器特性 → 状态向量 → 系统模型 → 实现
6. **如何在Cortex-M4上编写生产级KF代码**——float32、无堆分配、确定性时序

---

## 参考资料

| 资源 | 链接 |
|------|------|
| 卡尔曼1960年原始论文 | "A New Approach to Linear Filtering and Prediction Problems" |
| Welch & Bishop (2006) | "An Introduction to the Kalman Filter" —— 经典教程 |
| Simon D. (2006) | "Optimal State Estimation" —— 综合性教材 |
| Labbe R. | "Kalman and Bayesian Filters in Python" —— 优秀的交互式书籍 |
| BMI323数据手册 | `Utilities/Third_Party/BMI323/Datasheet/bst-bmi323-ds000.pdf` |
| BMP280数据手册 | `Utilities/Third_Party/BMP280/datasheet/BST-BMP280-DS001.pdf` |

---

**从 [阶段0：数学基础 →](00-math-prerequisites.md) 开始学习吧**