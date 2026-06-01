# GD32F30x 启动文件与链接脚本分析

## 目录

1. [概述](#1-概述)
2. [链接脚本 `gd32f303xB_flash.ld` 逐段解析](#2-链接脚本-gd32f303xb_flashld-逐段解析)
3. [启动文件 `startup_gd32f30x_hd.S` 逐行解析](#3-启动文件-startup_gd32f30x_hds-逐行解析)
4. [配合关系详解](#4-配合关系详解)
5. [常见问题](#5-常见问题)

---

## 1. 概述

### 1.1 这两个文件干什么

| 文件 | 作用 | 类比 |
|------|------|------|
| `gd32f303xB_flash.ld` | 链接脚本，告诉链接器芯片的内存布局、每个段放哪里 | 建筑图纸 |
| `startup_gd32f30x_hd.S` | 启动文件，芯片上电后执行的第一段代码 | 施工队 |

链接脚本**定义地址**，启动文件**使用地址**。

### 1.2 MCU 上电到 `main()` 的完整流程

```
┌─────────────────────────────────────────────────────────────┐
│  ① 硬件复位                                                  │
│     从 0x08000000 读 _sp → 设置 MSP（主栈指针）               │
│     从 0x08000004 读 Reset_Handler → 跳转执行                │
├─────────────────────────────────────────────────────────────┤
│  ② Reset_Handler (startup.S)                                 │
│     ├─ 拷贝 .data 段：Flash → RAM（初始化全局变量）           │
│     ├─ 清零 .bss 段（未初始化全局变量 → 0）                   │
│     ├─ bl SystemInit（配时钟，用户或 system_gd32f30x.c 提供）  │
│     ├─ bl __libc_init_array（C 运行时初始化）                  │
│     └─ bl main（跳到你的程序）                                │
├─────────────────────────────────────────────────────────────┤
│  ③ main() — 你的 C 代码开始执行                              │
└─────────────────────────────────────────────────────────────┘
```

### 1.3 文件名含义

- `gd32f303xB_flash.ld` — 适用于 GD32F303 **x**B 系列（128KB Flash），从 Flash 启动
- `startup_gd32f30x**_hd**.S` — 适用于 **HD**（High Density）密度变体
  - `cl` = Connectivity Line
  - `hd` = High Density（GD32F303C**B**T6 属于此类）
  - `xd` = Extra Density

---

## 2. 链接脚本 `gd32f303xB_flash.ld` 逐段解析

### 2.1 MEMORY 区域定义

```ld
MEMORY
{
  FLASH    (rx): ORIGIN = 0x08000000, LENGTH = 128K
  RAM      (xrw): ORIGIN = 0x20000000, LENGTH = 32K
}
```

| 项 | 值 | 含义 |
|----|-----|-------|
| `FLASH` | 区域名，后续引用用 | |
| `(rx)` | readable + executable | Flash 只读，CPU 从中取指令 |
| `ORIGIN = 0x08000000` | 起始地址 | GD32F30x 的 Flash 映射基址 |
| `LENGTH = 128K` | 大小 | GD32F303CBT6 的 Flash 容量 |
| `RAM` | 区域名 | |
| `(xrw)` | readable + writable + executable | RAM 读写 |
| `ORIGIN = 0x20000000` | 起始地址 | GD32F30x 的 SRAM 映射基址 |
| `LENGTH = 32K` | 大小 | GD32F303CBT6 的 SRAM 容量 |

**为什么是这些地址？**

查阅 GD32F30x 用户手册的"内存映射"章节：

```
0x08000000 - 0x0801FFFF    Flash (128KB)
0x20000000 - 0x20007FFF    SRAM  (32KB)
```

这些地址是芯片设计时固化的，不是程序员随意选的。

>`MEMORY` 定义了两个"容器"。后续每个段都要声明自己放在哪个容器里。

---

### 2.2 ENTRY 入口点

```ld
ENTRY(Reset_Handler)
```

- 告诉链接器：程序的入口符号是 `Reset_Handler`
- 主要影响 ELF 文件的入口字段，调试器会用
- 但实际上 Cortex-M 不是通过这个字段启动的（而是通过向量表），所以这一行对功能无影响，属于规范要求

---

### 2.3 堆栈大小定义

```ld
__stack_size = DEFINED(__stack_size) ? __stack_size : 2K;
__heap_size  = DEFINED(__heap_size)  ? __heap_size  : 1K;
```

**语法**：`DEFINED(符号) ? A : B`

如果符号已经在别处（编译命令行 `-D`）定义了，用已有值；否则用默认值。

**用途**：
- 大部分项目不需要改堆栈大小，用默认的 2K / 1K
- 特殊场景需要更大栈，编译时加 `-D__stack_size=4K` 即可覆盖
- 不需要修改链接脚本本身

**堆 vs 栈**：

| | 栈（Stack） | 堆（Heap） |
|---|-------------|------------|
| 用途 | 局部变量、函数调用返回地址 | `malloc()` / `new` 动态分配 |
| 管理方式 | 硬件自动（push/pop） | 程序员手动 |
| 默认大小 | 2KB | 1KB |
| 生长方向 | 向下（高地址→低地址） | 向上（低地址→高地址） |

---

### 2.4 `.vectors` 段 — 向量表定位

```ld
.vectors :
{
    . = ALIGN(4);
    KEEP(*(.vectors))
    . = ALIGN(4);
    __Vectors_End = .;
    __Vectors_Size = __Vectors_End - __gVectors;
} >FLASH
```

逐词拆解：

| 代码 | 含义 |
|------|-------|
| `.vectors :` | 定义一个输出段，名字叫 `.vectors` |
| `. = ALIGN(4)` | 当前位置 4 字节对齐 |
| `KEEP(...)` | **保留**括号内的内容，即使没人引用也不优化掉 |
| `*(.vectors)` | **所有**输入目标文件（`.o`）中名为 `.vectors` 的段 |
| `>` | 把内容放入... |
| `FLASH` | ...Flash 区域 |

**为什么向量表必须放在 Flash 开头？**

Cortex-M3/M4 硬件规定：

```
0x08000000  → 初始 MSP 值（栈顶指针）
0x08000004  → Reset_Handler 地址
0x08000008  → NMI_Handler 地址
0x0800000C  → HardFault_Handler 地址
...
```

芯片上电后，硬件自动从这些地址读值。如果向量表不在 0x08000000 开头，硬件取不到正确的入口地址，芯片直接跑飞。

**`.vectors` 段的内容来自哪里？**

来自 `startup_gd32f30x_hd.S` 第 91 行：

```asm
.section .vectors,"a",%progbits
__gVectors:
  .word _sp
  .word Reset_Handler
  ...
```

汇编器把这段内容放到名为 `.vectors` 的段中。链接器根据脚本指令，把它放在输出文件的 `.vectors` 段，然后放到 Flash 开头。

>`__Vectors_End` 和 `__Vectors_Size` 会被 CMSIS 的 `SystemInit()` 用来获取向量表信息（用于重定向向量表），通常不影响功能。

---

### 2.5 `.text` 段 — 代码存放

```ld
.text :
{
    . = ALIGN(4);
    *(.text)              @ 所有 .text 段
    *(.text*)             @ 所有 .text* 段（如 .text.main、.text.HardFault_Handler）
    *(.glue_7)            @ ARM-Thumb 互换跳板
    *(.glue_7t)
    *(.eh_frame)          @ 异常处理帧
    KEEP (*(.init))       @ 初始化函数
    KEEP (*(.fini))       @ 结束函数
    . = ALIGN(4);
    _etext = .;
} >FLASH
```

**`*(.text*)` 的通配匹配**：

| 输入段名 | 是否匹配 `*(.text*)` |
|----------|---------------------|
| `.text` | ✅ |
| `.text.main` | ✅ |
| `.text.HardFault_Handler` | ✅ |
| `.text.Reset_Handler` | ✅ |
| `.text.Default_Handler` | ✅ |

启动文件里每个处理函数都放在独立的段中（如 `.text.Reset_Handler`），都会被这个通配匹配到。

**`_etext`**：

`_etext = .` 把当前地址（代码段结尾）赋值给符号 `_etext`。这个值表示**代码在 Flash 中的结束位置**。

**`*(.glue_7)` / `*(.glue_7t)`**：

ARM7 时代的 ARM-Thumb 互换代码。对于 Cortex-M（仅 Thumb 模式），这些为空，可忽略。

**`*(.eh_frame)`**：

C++ 异常展开帧。C 项目为空。

>核心功能：所有函数的机器码都放在这里，在 Flash 中，CPU 直接从 Flash 取指执行。

---

### 2.6 `.rodata` 段 — 只读数据

```ld
.rodata :
{
    . = ALIGN(4);
    *(.rodata)
    *(.rodata*)
    . = ALIGN(4);
} >FLASH
```

**什么数据进 `.rodata`？**

```c
const int version = 3;              // → .rodata
const char* msg = "Hello World";    // 字符串 "Hello World" → .rodata
static const float pi = 3.14159;    // → .rodata
switch-case 跳转表                   // 编译器生成的 → .rodata
```

这些数据只读、不会改，放在 Flash 里不占 RAM。

---

### 2.7 `.ARM.*` 段 — 异常处理信息

三个段一起看：

```ld
.ARM.extab :                              // 异常展开表
{
    *(.ARM.extab* .gnu.linkonce.armextab.*)
} >FLASH

.ARM :                                    // 异常索引表
{
    __exidx_start = .;
    *(.ARM.exidx*)
    __exidx_end = .;
} >FLASH

.ARM.attributes :                         // ARM 属性
{
   *(.ARM.attributes)
} >FLASH
```

| 段 | 用途 | C 项目需要？ |
|----|------|------------|
| `.ARM.extab` | C++ 异常回溯表 | ❌ |
| `.ARM.exidx` | 栈回溯索引 | ❌（但即使 C 项目也可能因链接器行为而产生） |
| `.ARM.attributes` | ARM 属性标签（如浮点 ABI） | ✅（通常自动生成） |

**注意**：即使你不写 C++，如果调用了 `-O0` 或某些调试选项，编译器可能产生少量的 `.ARM.exidx` 内容。这种段即使出现也是空的或极小，不影响。

---

### 2.8 `.init_array` / `.fini_array` — C++ 构造/析构

```ld
.preinit_array :
{
    PROVIDE_HIDDEN (__preinit_array_start = .);
    KEEP (*(.preinit_array*))
    PROVIDE_HIDDEN (__preinit_array_end = .);
} >FLASH

.init_array :
{
    PROVIDE_HIDDEN (__init_array_start = .);
    KEEP (*(SORT(.init_array.*)))
    KEEP (*(.init_array*))
    PROVIDE_HIDDEN (__init_array_end = .);
} >FLASH

.fini_array :
{
    PROVIDE_HIDDEN (__fini_array_start = .);
    KEEP (*(.fini_array*))
    KEEP (*(SORT(.fini_array.*)))
    PROVIDE_HIDDEN (__fini_array_end = .);
} >FLASH
```

**用途**：

| 数组 | 何时调用 | 谁调用 |
|------|---------|--------|
| `.preinit_array` | 在 `.init_array` 之前 | `__libc_init_array()` |
| `.init_array` | 进入 `main()` 之前 | `__libc_init_array()` |
| `.fini_array` | `main()` 返回后 | `exit()` |

C 项目没有全局构造，这些段为空。C++ 项目中的全局对象构造，如：

```cpp
class Sensor {
    Sensor() { /* 构造 */ }
};
Sensor sensor;  // 构造指针放入 .init_array
```

启动文件的 `bl __libc_init_array` 会遍历 `.init_array`，调用每个函数指针。

>`PROVIDE_HIDDEN` 与 `PROVIDE` 类似，区别是生成的符号对外部不可见。

---

### 2.9 `.data` 段 — 已初始化全局变量（本节重点）

```ld
_sidata = LOADADDR(.data);
.data :
{
    . = ALIGN(4);
    _sdata = .;
    *(.data)
    *(.data*)
    . = ALIGN(4);
    _edata = .;
} > RAM AT> FLASH
```

#### 2.9.1 `> RAM AT> FLASH` 的含义

这是链接脚本中最核心也最难理解的概念。

**两个地址概念**：

| 概念 | 英文 | 含义 |
|------|------|------|
| **VMA** | Virtual Memory Address | 运行时地址（程序执行期间变量所在位置） |
| **LMA** | Load Memory Address | 加载地址（初始值在烧录文件中的存放位置） |

**`> RAM AT> FLASH` 分解**：

```
     VMA              LMA
> RAM          AT>   FLASH
 └─ 运行时在 RAM     └─ 初始值存在 Flash
```

**为什么需要这种分离？**

```c
int counter = 100;    // 已初始化的全局变量
```

1. 烧录时：`100` 这个值必须存在 Flash 中（掉电不丢失）
2. 运行时：`counter` 变量在 RAM 中（可读写）
3. 上电后：启动文件把 `100` 从 Flash 拷贝到 RAM

#### 2.9.2 三个关键符号

```ld
_sidata = LOADADDR(.data);     // LMA：初始值在 Flash 中的地址
// .data 段开始
_sdata = .;                     // VMA：运行时在 RAM 中的起始地址
*(.data)
_edata = .;                     // VMA：运行时在 RAM 中的结束地址
// .data 段结束
```

**`LOADADDR`**：获取一个段的加载地址（LMA）。

**链接器生成了什么？**

```
Flash 布局:                   RAM 布局:
┌──────────────────┐          ┌──────────────────┐
│ .vectors          │          │ .data (运行时)    │
│ .text             │          │ _sdata ─┐        │
│ .rodata           │          │ counter=100      │
│ ...               │          │ ...               │
│ ┌──────────────┐  │          │ _edata ─┘        │
│ │ .data 初始值  │  │  ───→   │ .bss             │
│ │ _sidata ─┐   │  │  拷贝   │ ...              │
│ │ counter=100│   │  │       │ .heap_stack      │
│ │ ...       │   │  │       └──────────────────┘
│ │ _sidata ─┘   │  │
│ └──────────────┘  │
│ .heap_stack       │
└──────────────────┘
```

#### 2.9.3 启动文件怎么用这些符号

```asm
ldr r0, =_sdata     @ RAM 目标地址
ldr r1, =_edata     @ RAM 结束地址
ldr r2, =_sidata    @ Flash 源地址
CopyData:
  ldr r3, [r2], #4  @ 从 Flash 读 4 字节
  str r3, [r0], #4  @ 写入 RAM
  cmp r0, r1        @ 是否拷贝完？
  bcc CopyData      @ 没完则继续
```

>`.data` 是唯一需要 VMA != LMA 的段。其他段 VMA == LMA。

---

### 2.10 `.bss` 段 — 未初始化/零初始化数据

```ld
.bss :
{
    _sbss = .;
    __bss_start__ = _sbss;
    *(.bss)
    *(.bss*)
    *(COMMON)
    _ebss = .;
    __bss_end__ = _ebss;
} > RAM
```

**什么数据进 `.bss`？**

```c
int buffer[256];            // 未初始化 → .bss
static int flag;            // 未初始化 → .bss
int counter = 0;            // 初始化为 0，很多编译器也放 .bss（优化）
```

**为什么只需要 `> RAM`，没有 `AT> FLASH`？**

因为初始值全是 0，不需要在 Flash 里存一份。启动文件直接把这整块 RAM 写成 0 即可。

**`*(COMMON)`**：

Fortran 等语言的未初始化全局变量存放段。C 语言中极少见。将其纳入 `.bss` 是为了兼容。

**`__bss_start__` / `__bss_end__`**：

CMSIS 标准符号名，与 `_sbss` / `_ebss` 指向同一位置，双命名提高兼容性。

---

### 2.11 `.heap_stack` — 堆和栈空间预留

```ld
.heap_stack :
{
    . = ALIGN(8);
    PROVIDE ( end = _ebss );
    PROVIDE ( _end = _ebss );
    . = . + __heap_size;         @ 当前位置往后挪 1KB（堆）
    PROVIDE( _heap_end = . );     @ 堆结束地址
    . = . + __stack_size;         @ 再往后挪 2KB（栈）
    PROVIDE( _sp = . );           @ 栈顶地址
    . = ALIGN(8);
} > RAM
```

**这个段比较特殊**：它没有输入内容（`*(...)`），只是通过移动当前位置 `.` 来预留空间。

**逐行拆解**：

| 行 | 含义 |
|----|-------|
| `. = ALIGN(8)` | 8 字节对齐（AAPCS 要求栈 8 字节对齐） |
| `PROVIDE ( end = _ebss )` | 定义符号 `end`，值为 `.bss` 结束地址（UNIX 传统） |
| `PROVIDE ( _end = _ebss )` | 同上，加下划线版本 |
| `. = . + __heap_size` | 当前位置+1KB，预留 1KB 堆空间 |
| `PROVIDE( _heap_end = . )` | 记录堆结束地址（`_sbrk()` 用） |
| `. = . + __stack_size` | 再+2KB，预留 2KB 栈空间 |
| `PROVIDE( _sp = . )` | 记录栈顶地址 |
| `. = ALIGN(8)` | 再次对齐 |

**`_sp`（栈顶指针）怎么算？**

```
RAM 起始:  0x20000000
RAM 大小:  32K = 0x8000
RAM 结束:  0x20008000

.bss 占用: 假设 1KB
堆:        1KB
栈:        2KB

_sp = 0x20008000 - (0 + 1K + 2K) ← 实际上是从下往上布局
     = 0x20008000 - 3K
     = 0x20007400
```

实际上 `.heap_stack` 段是从 `.bss` 结束后开始的。具体数值取决于 .bss 大小。

**栈生长方向**：

Cortex-M 使用**满递减栈**（Full Descending）：

```
内存高地址    _sp → ┌────────────┐
                     │ 已使用的栈  │ ← sp 实际指向这里
                     │ （向下生长） │
                     │            │
                     ├────────────┤
                     │ 堆（向上）  │
                     │            │
内存低地址            └────────────┘
```

PUSH 时 sp 减 4，POP 时 sp 加 4。

>`PROVIDE` 和普通符号定义的区别：`PROVIDE` 只在符号**没有被其他地方定义**时才生效。如果用户代码里也定义了 `_sp`，用户的定义优先。

---

### 2.12 GROUP 库链接

```ld
GROUP(libgcc.a libc.a libm.a libnosys.a)
```

| 库 | 提供什么 | 是否必需 |
|----|---------|---------|
| `libgcc.a` | 整数除法（`__aeabi_idiv`）、浮点运算辅助函数 | ✅ 几乎所有项目都需要 |
| `libc.a` | C 标准库（`printf`, `memcpy`, `strlen`, `malloc` 等） | ❌ 不用 C 库函数则可省略 |
| `libm.a` | 数学函数（`sin`, `cos`, `sqrt` 等） | ❌ 不用 math.h 则可省略 |
| `libnosys.a` | 系统调用哑实现（`_sbrk`, `_write`, `_exit` 等） | ❌ 提供自己的 syscalls.c 则可省略 |

`GROUP()` 等价于给每个库加 `-( ... -)`，即库中的成员只按需链接（用到了才链接进来）。

---

### 2.13 附：完整内存布局示意图

```
Flash 地址空间 (0x08000000 - 0x0801FFFF, 128KB)
┌──────────────────────────────────────┐ 0x08000000
│ .vectors (向量表, 约 300 字节)        │
├──────────────────────────────────────┤
│ .text (所有代码)                      │
│ .text.Reset_Handler                   │
│ .text.Default_Handler                 │
│ main() 的机器码                       │
│ SystemInit() 的机器码                  │
├──────────────────────────────────────┤
│ .rodata (字符串常量、const 变量)       │
├──────────────────────────────────────┤
│ .ARM.extab / .ARM.exidx              │
├──────────────────────────────────────┤
│ .preinit_array / .init_array         │
├──────────────────────────────────────┤
│ .data 初始值 (LMA = _sidata)          │
├──────────────────────────────────────┤ 0x0801FFFF
│ (剩余 Flash 空间)                     │
└──────────────────────────────────────┘

RAM 地址空间 (0x20000000 - 0x20007FFF, 32KB)
┌──────────────────────────────────────┐ 0x20000000
│ .data 运行时拷贝 (VMA = _sdata)       │
├──────────────────────────────────────┤
│ .bss (零初始化, _sbss - _ebss)        │
├──────────────────────────────────────┤
│ .heap (__heap_size = 1KB)            │
│ 堆向上增长 →                           │
├──────────────────────────────────────┤
│ .stack (__stack_size = 2KB)          │
│ ← 栈向下增长                          │
│ _sp → ─────────────────────────────  │
├──────────────────────────────────────┤ 0x20007FFF
│ (超出范围，不可用)                     │
└──────────────────────────────────────┘
```

**实际烧录文件 (.hex) 包含**：
1. Flash 中的全部内容（从 0x08000000 开始）
2. **不包含** RAM 中的内容（RAM 的内容由启动文件从 Flash 拷贝/清零生成）

---

## 3. 启动文件 `startup_gd32f30x_hd.S` 逐行解析

### 3.1 汇编环境设置

```asm
.syntax unified          @ 使用统一汇编语法
.cpu cortex-m4           @ 目标 CPU 为 Cortex-M4
.fpu fpv4-sp-d16         @ 启用 FPU（单精度浮点，16个双精度寄存器）
.thumb                   @ Thumb2 指令集
```

**逐条解释**：

| 指令 | 说明 |
|------|------|
| `.syntax unified` | 使用 UAL（Unified Assembler Language）语法。旧式 `LDR` / `STR` 写法与现代写法均支持 |
| `.cpu cortex-m4` | 告诉汇编器生成 Cortex-M4 指令，使能 FPU 和 DSP 扩展指令 |
| `.fpu fpv4-sp-d16` | 启用浮点单元。`fpv4-sp-d16` = FPv4 单精度，16 个 64 位双精度寄存器（`d0-d15`） |
| `.thumb` | Cortex-M4 只支持 Thumb/Thumb2 指令集，不支持 ARM 指令集 |

**`.fpu` 的几种选项**：

| 选项 | 含义 |
|------|------|
| `fpv4-sp-d16` | Cortex-M4F 标准配置 |
| `softvfp` | 不使用硬件 FPU，用软件模拟 |
| `fpv5-d16` | Cortex-M7 用的 |

---

### 3.2 引用链接脚本符号

```asm
.global Default_Handler

/* necessary symbols defined in linker script to initialize data */
.word  _sidata
.word  _sdata
.word  _edata
.word  _sbss
.word  _ebss
```

**`.global Default_Handler`**：

声明 `Default_Handler` 为全局符号，其他目标文件（`.o`）可以引用它。

**`.word _sidata`**（5 个符号引用）：

这里的 `.word` 不是指令，是**数据定义指令**。它告诉汇编器：

> 在这里预留一个 4 字节空间，填上符号 `_sidata` 的值（链接时解析）。

用反汇编看这条的效果：

```
原始汇编： .word _sidata
编译后：   0x00000000    <-- 占位，链接后变成实际地址
链接后：   0x08001234    <-- 填上 _sidata 的真实值
```

**为什么启动文件要用 `.word` 而不是直接 `ldr r0, =_sidata` 来引用这些符号？**

因为汇编器处理 `ldr r0, =_sidata` 时，会生成一条 PC 相对加载指令，需要一个**文字池（literal pool）**来存放地址值。这个文字池通常放在函数末尾。而这里的 5 个 `.word` 是放在向量表之前，作为文字池使用的。

两种方式效果一样，只是安排位置不同。

---

### 3.3 Reset_Handler — 上电执行的 5 步

#### 3.3.1 段声明

```asm
.section  .text.Reset_Handler
.weak  Reset_Handler
.type  Reset_Handler, %function
```

| 指令 | 含义 |
|------|-------|
| `.section .text.Reset_Handler` | 把后续代码放到名为 `.text.Reset_Handler` 的段中 |
| `.weak Reset_Handler` | `Reset_Handler` 声明为**弱符号**。如果有其他 `.o` 文件定义了非 weak 的 `Reset_Handler`，那个优先 |
| `.type Reset_Handler, %function` | 标记为函数，生成调试符号 |

**为什么要 weak？**

允许用户在 C 代码中提供自己的 `Reset_Handler` 覆盖启动文件中的汇编实现。不过实际上很少有人会覆盖 `Reset_Handler`。

---

#### 3.3.2 data 段拷贝（第 46-61 行）

```asm
Reset_Handler:
  movs r1, #0          @ r1 = 0，用作偏移量
  b DataInit            @ 跳转到 DataInit（下面的标签）

CopyData:
  ldr r3, =_sidata     @ r3 = _sidata 的地址（Flash 中 data 初始值）
  ldr r3, [r3, r1]     @ r3 = 从 Flash 读 4 字节（以 r1 为偏移）
  str r3, [r0, r1]     @ 将 r3 写入 RAM 地址 (r0 + r1)
  adds r1, r1, #4      @ r1 += 4（处理下一个字）

DataInit:
  ldr r0, =_sdata      @ r0 = _sdata（RAM 中 data 段起始）
  ldr r3, =_edata      @ r3 = _edata（RAM 中 data 段结束）
  adds r2, r0, r1      @ r2 = 当前已拷贝地址（r0 + r1）
  cmp r2, r3           @ 比较 r2 和 r3
  bcc CopyData         @ if (r2 < r3) 跳转 CopyData，继续拷贝
  ldr r2, =_sbss       @ data 拷贝完成，准备清 bss
  b Zerobss             @ 跳转到 Zerobss
```

**第一次执行流**：

```
Reset_Handler:
  movs r1, #0          r1 = 0
  b DataInit           跳转

DataInit:
  ldr r0, =_sdata      r0 = _sdata（RAM 起始）
  ldr r3, =_edata      r3 = _edata（RAM 结束）
  adds r2, r0, r1      r2 = _sdata + 0 = _sdata
  cmp r2, r3           _sdata < _edata ? → 一般是（有 data）
  bcc CopyData         跳转 CopyData

CopyData:
  ldr r3, =_sidata     r3 = _sidata（Flash 中初始值的地址）
  ldr r3, [r3, r1]     从 _sidata 读 4 字节 → r3
  str r3, [r0, r1]     写入 RAM (_sdata + 0)
  adds r1, r1, #4      r1 = 4

DataInit:               ← 第二次到这里
  adds r2, r0, r1      r2 = _sdata + 4
  cmp r2, r3           _sdata+4 < _edata ?
  bcc CopyData         小于则继续...

...反复直到拷贝完成...
```

这段代码用了一个比较精巧的写法：

1. 先把 r1 清零
2. 跳转到 DataInit 计算拷贝范围
3. 如果 data 段为空（`_sdata == _edata`），第一次 cmp 就不小于，不进入 CopyData 循环
4. 如果 data 段非空，进入 CopyData 循环每次拷 4 字节，r1 递增

>**为什么不用常见的 do-while 结构？** 因为要先判断 data 段是否为空。如果 data 段为空（`_sdata == _edata`），应该直接跳过拷贝。这种结构先判断再执行，更安全。

---

#### 3.3.3 bss 段清零（第 65-72 行）

```asm
FillZerobss:
  movs r3, #0          @ r3 = 0
  str r3, [r2], #4     @ 向 [r2] 写 0，然后 r2 += 4（后变址）

Zerobss:
  ldr r3, = _ebss      @ r3 = _ebss（bss 段结束地址）
  cmp r2, r3           @ 比较当前地址 r2 与结束地址 r3
  bcc FillZerobss      @ if (r2 < r3) 继续清零
```

**`str r3, [r2], #4` 的后变址**：

这是 ARM 的"后变址"寻址模式：

1. 先把 r3 的值写入 r2 指向的地址
2. 然后 r2 = r2 + 4

等价于：

```c
*r2++ = 0;   // C 语言
```

**进入时 r2 的值**：

在 data 段拷贝的最后，执行了 `ldr r2, =_sbss; b Zerobss`，所以 r2 初始为 `_sbss`。

**如果 bss 段为空（`_sbss == _ebss`）**：

```
Zerobss:
  ldr r3, = _ebss    r3 = _sbss
  cmp r2, r3         相等
  bcc FillZerobss    不跳转（bcc 要求小于才跳）
  → 跳过清零
```

---

#### 3.3.4 调用 SystemInit（第 73-78 行）

```asm
  /* Call SystemInit function */
  bl  SystemInit
  /* Call static constructors */
  bl __libc_init_array
  /*Call the main function */
  bl main
  bx lr
```

| 指令 | 含义 |
|------|-------|
| `bl SystemInit` | 调用 SystemInit 函数（Branch and Link） |
| `bl __libc_init_array` | 调用 C 运行时初始化（遍历 `.init_array`） |
| `bl main` | 调用 main() |
| `bx lr` | 返回到链接寄存器中的地址（如果 main 回来了） |

**bl（Branch and Link）**：

```asm
bl label
```
等价于：
```
lr = 当前地址 + 4    @ 保存返回地址到 lr（R14）
pc = label 的地址     @ 跳转到 label
```

所以 `bl main` 执行后：
- `lr` 保存了 `bl` 下一条指令（`bx lr`）的地址
- 如果 `main()` 执行了 `return`，会返回这里
- 但 `main()` 通常是死循环，不会返回——即使返回，`bx lr` 也回不到有意义的地方

**`__libc_init_array` 做了什么？**：

1. 调用 `_init()`（如果有）
2. 遍历 `.preinit_array` 数组，依次调用其中的函数指针
3. 遍历 `.init_array` 数组，依次调用其中的函数指针

对于纯 C 项目，这些数组都是空的，这个函数几乎不做事就被调用了。

**一些 newlib 版本要求必须调用 `__libc_init_array`**，否则 printf 等函数可能崩溃。

---

### 3.4 Default_Handler — 默认中断死循环

```asm
.section .text.Default_Handler,"ax",%progbits
Default_Handler:
Infinite_Loop:
  b Infinite_Loop
  .size Default_Handler, .-Default_Handler
```

**`"ax",%progbits` 标志**：

| 标志 | 含义 |
|------|-------|
| `a` | 可分配（allocatable），段会被加载到内存 |
| `x` | 可执行（executable），包含代码 |
| `%progbits` | 段包含程序数据（而非调试信息） |

**`b Infinite_Loop`**：

无限循环自身。这是所有未实现中断处理器的最终归宿。

**`.size Default_Handler, .-Default_Handler`**：

计算并记录 `Default_Handler` 函数的大小（当前地址 - 函数起始地址），用于调试。

---

### 3.5 向量表 `__gVectors`

```asm
.section  .vectors,"a",%progbits
.global __gVectors

__gVectors:
                    .word _sp                     /*    0: Top of Stack (MSP) */
                    .word Reset_Handler           /*    1: Reset Handler */
                    .word NMI_Handler             /*    2: NMI */
                    .word HardFault_Handler       /*    3: Hard Fault */
                    .word MemManage_Handler       /*    4: MPU Fault */
                    .word BusFault_Handler        /*    5: Bus Fault */
                    .word UsageFault_Handler      /*    6: Usage Fault */
                    .word 0                       /*    7: Reserved */
                    .word 0                       /*    8: Reserved */
                    .word 0                       /*    9: Reserved */
                    .word 0                       /*   10: Reserved */
                    .word SVC_Handler             /*   11: SVCall */
                    .word DebugMon_Handler        /*   12: Debug Monitor */
                    .word 0                       /*   13: Reserved */
                    .word PendSV_Handler          /*   14: PendSV */
                    .word SysTick_Handler         /*   15: SysTick */
                    /* --- 外设中断，从 16 号开始 --- */
                    .word WWDGT_IRQHandler        /*   16: Window Watchdog Timer */
                    .word LVD_IRQHandler          /*   17: LVD */
                    .word TAMPER_IRQHandler       /*   18: Tamper */
                    .word RTC_IRQHandler          /*   19: RTC */
                    .word FMC_IRQHandler          /*   20: FMC */
                    /* ... 一直到 75 号 ... */
                    .word DMA1_Channel3_4_IRQHandler /* 75: DMA1 Channel3/4 */
```

#### 3.5.1 Cortex-M 的向量表机制

Cortex-M 处理器上电后，硬件自动执行以下操作：

```
① 读取 0x00000000(或 0x08000000) 的值 → MSP（主栈指针）
② 读取 0x00000004(或 0x08000004) 的值 → PC（程序计数器）
③ 从 PC 的值开始执行（即跳转到 Reset_Handler）
```

**地址映射**：GD32F30x 的 Flash 被映射到 `0x08000000`。

#### 3.5.2 向量表偏移（SCB->VTOR）

Cortex-M3/M4 允许通过 `SCB->VTOR`（向量表偏移寄存器）重定位向量表。默认值为 `0x00000000`（指向 Flash）。

当启用 Bootloader 时，需要把 VTOR 改为应用程序的偏移地址。

#### 3.5.3 第一个 `.word _sp` 为什么必须是栈顶？

处理器发生异常/中断时，自动压栈（push r0-r3, r12, lr, pc, psr），这些压栈需要栈空间。

如果 `_sp` 指向无效地址（如 0），第一次压栈就会触发 HardFault。

**MSP 初始值计算**：

扇区 `.heap_stack` 中，`_sp` 的计算：

```
RAM 结束 (0x20008000)
  减去 .data 大小
  减去 .bss 大小
  减去 __heap_size (1KB)
  减去 __stack_size (2KB)
  = _sp 的值
```

实际上 `_sp` 是 `.heap_stack` 段的结尾，也就是 RAM 最高可用地址。

---

### 3.6 弱符号声明

```asm
.weak NMI_Handler
.thumb_set NMI_Handler,Default_Handler

.weak HardFault_Handler
.thumb_set HardFault_Handler,Default_Handler

.weak SysTick_Handler
.thumb_set SysTick_Handler,Default_Handler

/* ... 每个中断一个 ... */
```

#### 3.6.1 基本原理

```asm
.weak SysTick_Handler           ①
.thumb_set SysTick_Handler, Default_Handler   ②
```

| 行 | 含义 |
|----|-------|
| ① | 声明 `SysTick_Handler` 为**弱符号**（weak symbol） |
| ② | `SysTick_Handler` 的值 = `Default_Handler` 的地址（且标记为 Thumb 函数） |

#### 3.6.2 weak 链接规则

**如果 C 代码没写 `SysTick_Handler`**：

```
链接：使用 weak 定义 → SysTick_Handler = Default_Handler
效果：SysTick 中断触发 → 跑进死循环
```

**如果 C 代码写了 `SysTick_Handler`**：

```c
void SysTick_Handler(void) {
    // 用户自己的处理
    delay_decrement();
}
```

```
链接：C 代码的强符号优先 → SysTick_Handler = 用户函数的地址
效果：SysTick 中断触发 → 执行用户代码
```

**`thumb_set` 确保地址的 LSB 为 1**（Thumb 标记）。Cortex-M 要求函数地址 LSB=1 表示 Thumb 模式（硬件强制 Thumb）。

#### 3.6.3 如果不写 weak 声明会怎样

如果启动文件直接写：

```asm
.word Default_Handler    @ SysTick 向量
```

那么即使 C 代码写了 `SysTick_Handler`，链接器也会报符号重定义错误。`weak` 机制是实现"默认实现"的关键。

---

## 4. 配合关系详解

### 4.1 链接脚本定义符号 → 启动文件引用符号 → 硬件使用

```
链接脚本                          启动文件                        硬件
─────────                        ─────────                      ────
MEMORY { FLASH,RAM }             .syntax unified
                                 .cpu cortex-m4
ENTRY(Reset_Handler)              .fpu fpv4-sp-d16
                                  .thumb
__stack_size = 2K
__heap_size = 1K                  .word _sidata
                                  .word _sdata
.vectors > FLASH    ────────→    .section .vectors           ────→  上电从 0x08000000 读
                                                                    向量表
.text > FLASH       ────────→    .section .text.Reset_Handler
                                  Reset_Handler:
                                    bl SystemInit
                                    bl main
_sdata = .                        ldr r0, =_sdata
_edata = .                        ldr r1, =_edata
_sidata = LOADADDR(.data)         ldr r2, =_sidata
.data > RAM AT> FLASH             拷贝 data: Flash → RAM

_sbss = .                         ldr r2, =_sbss
_ebss = .                         ldr r3, =_ebss
.bss > RAM                        清零 bss

_sp = .                          .word _sp                  ────→  上电设 MSP 栈指针
```

### 4.2 关键符号对照表

| 符号 | 定义位置 | 值 | 谁使用 |
|------|---------|-----|--------|
| `_sidata` | 链接脚本 `.ld` | `.data` 段在 Flash 中的加载地址（LMA） | 启动文件 data 拷贝的源 |
| `_sdata` | 链接脚本 `.ld` | `.data` 段在 RAM 中的起始地址（VMA） | 启动文件 data 拷贝的目标起始 |
| `_edata` | 链接脚本 `.ld` | `.data` 段在 RAM 中的结束地址（VMA） | 启动文件 data 拷贝的目标结束 |
| `_sbss` | 链接脚本 `.ld` | `.bss` 段起始地址 | 启动文件 bss 清零起始 |
| `_ebss` | 链接脚本 `.ld` | `.bss` 段结束地址 | 启动文件 bss 清零结束 |
| `_etext` | 链接脚本 `.ld` | 代码段结束地址 | 调试/计算大小 |
| `_sp` | 链接脚本 `.ld` | 栈顶地址（RAM 最高可用） | 硬件上电设 MSP |
| `_heap_end` | 链接脚本 `.ld` | 堆结束地址 | `_sbrk()` 限制 malloc 上限 |
| `__gVectors` | 启动文件 `.S` | 向量表基址 | 调试器、VTOR |
| `Reset_Handler` | 启动文件 `.S` | 复位入口函数地址 | 硬件第 2 个字读取 |
| `SystemInit` | C 文件 | 系统时钟初始化 | 启动文件 `bl` 调用 |
| `main` | C 文件 | 主函数 | 启动文件 `bl` 调用 |

### 4.3 内存从烧录到运行的完整变迁

**烧录前（.hex 文件内容）**：

```
Flash 烧录内容（按地址排序）:
0x08000000: _sp 的值（如 0x20007C00）
0x08000004: Reset_Handler 的地址（如 0x08000100）
0x08000008: NMI_Handler 的地址
...
0x08000100: Reset_Handler 的机器码
0x08000200: main() 的机器码
0x08001000: 字符串常量 "Hello"
...
0x08002000: .data 初始值（如 counter=100 的 4 字节）
0x08002004: 下一个全局变量的初始值
...
```

**上电后运行中**：

```
Flash (不变):                    RAM (动态):
0x08000000 向量表                0x20000000 .data 段（已初始化全局变量）
0x08000100 Reset_Handler        0x20000100 counter = 100
0x08000200 main()               0x20000200 ...
0x08001000 "Hello"              0x20001000 .bss 段（零初始化）
0x08002000 data 初始值           0x20001000 buffer[256] = {0}
                                0x20001400 ...
                                0x20001C00 堆（1KB，malloc 使用）
                                0x20002000 栈（2KB，局部变量）
                                0x20002400 ← _sp（栈顶）
```

---

## 5. 常见问题

### 5.1 为什么链接脚本要用 `DEFINED` 检查堆栈大小？

```ld
__stack_size = DEFINED(__stack_size) ? __stack_size : 2K;
```

因为链接脚本可能被多个项目共用。如果某项需要更大的栈，只需在编译命令加：

```
arm-none-eabi-gcc -D__stack_size=4K ...
```

不需要复制并修改链接脚本。

### 5.2 `.data` 的 LMA 和 VMA 区别是什么？

| 概念 | 说明 | 例子 |
|------|------|------|
| LMA（Load Memory Address） | 初始值烧录时存放的地址 | 0x0800A000（Flash 中） |
| VMA（Virtual Memory Address） | 变量运行时所在的地址 | 0x20000000（RAM 中） |

链接脚本写 `> RAM AT> FLASH`，意思是 VMA 在 RAM，LMA 在 Flash。

### 5.3 如果忘了清零 `.bss` 会怎样？

```c
int flag;           // 未初始化
if (flag) { ... }   // 判断结果不确定
```

- 上电后 RAM 内容是随机的（可能是 0x55、0xAA、上次运行残留等）
- 未清零的 `.bss` 变量值随机，程序行为不可预测
- 正确行为：C 标准规定未初始化的全局变量值为 0

**后果**：如果你跳过了 bss 清零，程序中所有未初始化全局变量都是"脏"值。

### 5.4 向量表必须 4 字节对齐吗？

是的。Cortex-M 要求向量表**至少 256 字节对齐**（即地址的低 8 位为 0）。因为 VTOR 寄存器只有高 24 位可配。

启动文件的写法：
```asm
.section .vectors,"a",%progbits
```
结合链接脚本的：
```ld
. = ALIGN(4);
KEEP(*(.vectors))
```
此时 `.vectors` 段恰好被放在 Flash 开头 `0x08000000`，天然满足 256 字节对齐。

但如果不是放在 Flash 开头（如 Bootloader 跳转后的应用程序），必须确保向量表基址 256 字节对齐。

### 5.5 堆和栈为什么要放在一起？

实际上堆和栈不放在 `.heap_stack` 这个段里——堆和栈都是**运行时动态使用**的，不是烧录内容。

`.heap_stack` 段的作用只是**预留空间**：

```
堆：从 _heap_start（= _ebss）向上增长
栈：从 _sp 向下增长
         ┌──────────────┐
         │  data / bss   │
         ├──────────────┤
堆向上 → │   堆 (1KB)    │
         ├──────────────┤
         │   空闲区域     │
         ├──────────────┤
栈向下 → │   栈 (2KB)    │
         ├──────────────┤
         │ 不可用(超出)   │
         └──────────────┘
```

堆栈之间的空闲区域是两个方向都可以使用的**缓冲区**。在堆和栈之间没有硬边界，如果两者都大量使用，最终会在中间碰撞（这就是"堆栈溢出"）。

### 5.6 `PROVIDE` 和直接赋值的区别？

```ld
_sp = .;              // 强制定义：即使别处也定义了 _sp，用这里的值
PROVIDE(_sp = .);     // 弱定义：只有当 _sp 没有被其他地方定义时才使用
```

建议使用 `PROVIDE`，让用户有能力通过 C 代码或编译选项覆盖。

### 5.7 .ld 文件中的 `.`（点）是什么？

`.` 是**当前位置计数器**（location counter）。始终指向当前处理到的输出地址。

```ld
. = ALIGN(4);         // 把当前位置对齐到 4 的倍数
_etext = .;           // 把当前地址赋值给 _etext
. = . + __heap_size;  // 把当前位置向后挪动 __heap_size 字节（预留空间）
```

### 5.8 为什么启动文件用汇编而不是 C？

C 语言运行需要栈，而栈的初始化必须先于 C 代码执行——这就是鸡生蛋的问题。所以：

1. 只能先用汇编写 `Reset_Handler`
2. 初始化栈指针（_sp 的值由向量表提供）
3. 初始化 data/bss
4. 再调 C 函数（这时栈已经可用了）

### 5.9 如果只写 `int main(void) { while(1); }` 不写 `SystemInit` 会怎样？

链接时报错：

```
undefined reference to `SystemInit'
```

因为启动文件强制调用了 `bl SystemInit`。解决方案：

```c
// 最简单的 SystemInit
void SystemInit(void) {
    // 使用内部 8MHz RC 振荡器，什么也不做也可以
}
```

或者在链接时加上 `--defsym=SystemInit=0`（但这样 SystemInit 被指向地址 0，会触发 HardFault），不推荐。

正确的做法是提供一个最小 SystemInit：

```c
void SystemInit(void) {
    /* 设置 Flash 等待周期 */
    /* 启用 FPU（如果需要） */
    /* 配置系统时钟（如果不需要精确时序，可以空着） */
}
```

---

## 总结

| | 链接脚本 `.ld` | 启动文件 `.S` |
|---|---|---|
| 角色 | 地图（定义地址） | 施工队（使用地址） |
| 定义 | 内存布局、段位置、关键符号 | 向量表、复位处理、中断默认实现 |
| 硬件直接使用 | 否（链接器读取） | 是（向量表） |
| 所需知识 | 链接器脚本语法 | ARM 汇编 |
| 修改频率 | 换 MCU 时才改 | 基本不改 |

完整的"从 0 到 main"流程：

```
源代码 → 编译 → 链接(.ld指导) → .elf → .hex
                                         ↓
                                     烧录到 Flash 0x08000000
                                         ↓
                                     芯片上电
                                         ↓
                                     硬件读向量表 → MSP + Reset_Handler
                                         ↓
                                     startup.S 执行
                                         ↓
                                     SystemInit() → main()
```

---

*撰写日期：2026-06-01*
*基于 GD32F30x_Firmware_Library_V3.0.3*
