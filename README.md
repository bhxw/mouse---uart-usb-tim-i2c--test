# Air Mouse — 空中鼠标 (STM32 + MPU6050 + USB HID)

基于 STM32F103C8 + MPU6050 的空中鼠标，MPU6050 绑在右手食指上，通过食指运动控制光标。USB HID 协议模拟鼠标，陀螺仪角速度映射到光标位移。

## 硬件平台

| 组件 | 型号/配置 |
|------|-----------|
| MCU | STM32F103C8 (Cortex-M3, 72MHz) |
| 传感器 | MPU6050 (I2C1, PB6/PB7, 地址 0xD0) |
| USB | USB FS — HID Mouse |
| 调试串口 | USART1 (PA9/PA10, 115200) |
| IDE | Keil MDK-ARM v5 (ARMCC) |
| 代码生成 | STM32CubeMX |

## 项目结构

```
Core/Src/main.c              — 主程序（自动初始化、弹道加速、HID发送）
Core/Src/tim.c               — TIM2 定时器 (1KHz中断，10分频→100Hz采样)
Core/Src/i2c.c               — I2C1 驱动
Core/Src/usart.c             — USART1 调试串口
MDK-ARM/user/MPU6050.c/.h    — MPU6050 驱动（HAL I2C 14字节突发读取）
MDK-ARM/user/MPU6050_Reg.h   — MPU6050 寄存器宏定义
USB_DEVICE/App/usb_device.c  — USB HID 设备初始化
USB_DEVICE/App/usbd_desc.c   — USB 设备描述符
```

## main.c 数据处理流水线

```
上电
 │
 ├─ 自动静止检测 (≤5秒超时)
 │   ├─ O(1) 滑动方差窗口 (20样本, 200ms)
 │   ├─ 3轴方差 < 0.5 °²/s² → 静止
 │   ├─ 采集 100 样本 → 计算零偏 bias_xyz
 │   └─ 超时 fallback: bias=0
 │
 ├─ 加载出厂默认增益 (gain_Z+/Z-/X+/X-)
 │
 └─ RUNNING 模式 (100Hz)
     │
     ├─ MPU6050 14字节突发读取
     ├─ raw / GYRO_SCALE - bias → gyro_x/y/z_dps (°/s)
     │
     ├─ 1. 陀螺级死区 (±4°/s) — 滤除零偏残余
     ├─ 2. 分向增益预缩放          — 四方向独立增益
     ├─ 3. 指针弹道加速             — 非线性映射
     ├─ 4. 亚像素累加器             — 消除量化不对称
     ├─ 5. 死区 + HID SendReport
     │
     ├─ 6. 偏置 EMA 在线跟踪       — 静止时慢速修正 bias
     └─ 7. 积分抗漂 (5秒结算)     — 系统性偏差纠正
```

## 已实现功能

### 自动零偏采集（替代旧版校准舞）

上电后**不需要用户配合**。传感器自动检测静止状态（滑动方差窗口），采集 100 个样本计算零偏。超时 5 秒未检测到静止则 bias=0 进入运行。

相关宏：`STILL_VAR_WINDOW`(20), `STILL_VAR_THRESH`(0.5), `ZERO_SAMPLES`(100), `ZERO_TIMEOUT`(500)

### 出厂默认分向增益

基于右利手食指生物力学经验值，**无需校准摆动**：

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `gain_z_pos` | 0.60 | 右摆（食指外展，幅度大速度快） |
| `gain_z_neg` | 0.90 | 左摆（食指内收，1.5x 补偿不对称） |
| `gain_x_pos` | 0.30 | 上摆 |
| `gain_x_neg` | 0.30 | 下摆 |

宏：`GAIN_Z_POS_DEFAULT` 等 4 个，可在 `main.c` 头部调整。

### 指针弹道加速

非线性映射解决「精度 vs 速度」矛盾：
- **精密区** (≤20°/s)：线性 1:1 响应，精准定位
- **弹道区** (>20°/s)：`speed = 20 + 0.6×(ω-20)^1.5`，大幅运动自动放大 2~3×

用 `x * sqrtf(x)` 实现 `powf(x, 1.5)`，避免 FPU 软浮点开销。

宏：`BALLISTIC_THRESH`(20.0), `BALLISTIC_SCALE`(0.6)

### 亚像素累加器

光标位移用 float 累加，只取整数部分发送 HID，余数结转下一帧。消除 `int8_t` 截断造成的不对称漂移——这是 P0 版本光标右偏的主因。

### 偏置 EMA 在线跟踪

运行时检测静止（角速度 < 0.3°/s），连续 30 帧 (~300ms) 后触发 EMA 更新：
`bias = 0.999×bias + 0.001×inst_bias`

时间常数 τ ≈ 10 秒，缓慢跟踪温漂。

宏：`BIAS_EMA_ALPHA`(0.999), `BIAS_STILL_WINDOW`(30), `BIAS_STILL_VAR`(0.3)

### 积分抗漂（安全网）

每 5 秒结算一次净位移。若累计超过 50px，视为系统性漂移，微调 bias 纠正。

宏：`ANTI_DRIFT_WINDOW`(500), `ANTI_DRIFT_THRESH`(50.0), `ANTI_DRIFT_K`(0.001)

---

## 可调参数一览 (main.c)

### 基础参数

| 宏 | 默认值 | 含义 |
|----|--------|------|
| `GYRO_SCALE` | 65.6f | MPU6050 ±500°/s 量程灵敏度 |
| `DEAD_ZONE_DPS` | 4.0f | 陀螺级死区 (°/s) |

### 出厂增益

| 宏 | 默认值 | 含义 |
|----|--------|------|
| `GAIN_Z_POS_DEFAULT` | 0.60f | 右摆增益 |
| `GAIN_Z_NEG_DEFAULT` | 0.90f | 左摆增益（1.5x 补偿） |
| `GAIN_X_POS_DEFAULT` | 0.30f | 上摆增益 |
| `GAIN_X_NEG_DEFAULT` | 0.30f | 下摆增益 |

### 弹道加速

| 宏 | 默认值 | 含义 |
|----|--------|------|
| `BALLISTIC_THRESH` | 20.0f | 精密区上限 (°/s) |
| `BALLISTIC_SCALE` | 0.6f | 弹道区缩放因子 |

### 自动静止检测

| 宏 | 默认值 | 含义 |
|----|--------|------|
| `STILL_VAR_WINDOW` | 20 | 方差窗口（样本数） |
| `STILL_VAR_THRESH` | 0.5f | 静止方差阈值 (°²/s²) |
| `ZERO_SAMPLES` | 100 | 零偏采样数 (~1秒) |
| `ZERO_TIMEOUT` | 500 | 静止等待超时 (~5秒) |

### 在线偏置跟踪

| 宏 | 默认值 | 含义 |
|----|--------|------|
| `BIAS_EMA_ALPHA` | 0.999f | EMA 系数 (τ≈10s) |
| `BIAS_STILL_WINDOW` | 30 | 静止判定帧数 |
| `BIAS_STILL_VAR` | 0.3f | 在线静止阈值 (°²/s²) |

### 积分抗漂

| 宏 | 默认值 | 含义 |
|----|--------|------|
| `ANTI_DRIFT_WINDOW` | 500 | 结算周期 (~5秒) |
| `ANTI_DRIFT_THRESH` | 50.0f | 触发阈值 (像素) |
| `ANTI_DRIFT_K` | 0.001f | 纠正增益 (°/s per px) |

---

## MPU6050 配置

| 寄存器 | 值 | 含义 |
|--------|-----|------|
| SMPLRT_DIV | 0x08 | 采样率 1KHz÷9 ≈ 111Hz |
| CONFIG (DLPF) | 0x06 | 带宽 ~5Hz |
| GYRO_CONFIG | 0x08 | ±500°/s |
| ACCEL_CONFIG | 0x00 | ±2g |

---

## 设计文档（待实现）

| 文档 | 内容 | 状态 |
|------|------|------|
| [DESIGN_P2_CALIBRATION_V2](DESIGN_P2_CALIBRATION_V2.md) | 校准架构 V2 详细设计 | ✅ 已实现 |
| [DESIGN_P3_BUTTONS_LR](DESIGN_P3_BUTTONS_LR.md) | 左右键 (EXTI + 消抖状态机) | 📋 设计中 |
| [DESIGN_P4_BUTTON_RESET](DESIGN_P4_BUTTON_RESET.md) | 复位键 (长按抬起-复位) | 📋 设计中 |

---

## 开发日志

| 日期 | 内容 |
|------|------|
| 2026-05-13 | USB HID 通，TIM 通，UART 通 |
| 2026-05-14 | MPU6050 I2C 通，加入零偏校准和死区 |
| 2026-06-03 | P0: 分向灵敏度校准 V1（3阶段状态机，后废弃） |
| 2026-06-03 | P1: VS Code IntelliSense 配置修复 |
| 2026-06-03 | P2 V2: 自动静止检测 + 出厂增益 + 弹道加速 + 亚像素累加器 + EMA 偏置跟踪 + 积分抗漂 |
| 2026-06-03 | P3/P4 设计文档：左右键 + 复位键方案 |
