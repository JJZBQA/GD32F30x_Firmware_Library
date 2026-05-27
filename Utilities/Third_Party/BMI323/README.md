# BMI323 6-Axis IMU Sensor Library (GD32F303)

> Bosch Sensortec BMI3XY SensorAPI v2.4.0 — 适配 GD32F303CBT6

## 目录结构

```
BMI323/
├── Source/                    # 原厂 API 源文件
│   ├── bmi3.c / bmi3.h       # BMI3 通用接口层
│   ├── bmi3_defs.h            # BMI3 通用数据结构
│   ├── bmi323.c / bmi323.h    # BMI323 专用 API
│   └── bmi323_defs.h          # BMI323 宏与函数指针
├── Examples/                  # 34 个官方示例 (accel, gyro, tap, step_counter, 等)
├── Datasheet/
│   └── bst-bmi323-ds000.pdf   # 官方数据手册
├── API_Documentation.md       # 中文 API 解析文档（含 Mermaid 图）
└── LICENSE                    # BSD-3-Clause
```

## 快速开始

1. 在 `Source/` 的 HAL 层实现 `read` / `write` / `delay_us` 三个函数指针
2. 调用 `bmi323_init()` → `bmi323_configure_enhanced_flexibility()`
3. 配置传感器参数并读取数据

详见 [API_Documentation.md](API_Documentation.md)。

## 资料来源

- 官方 API 仓库: https://github.com/boschsensortec/BMI3XY_SensorAPI
- Datasheet: Bosch Sensortec BST-BMI323-DS000
