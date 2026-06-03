# Air Mouse — 空中鼠标 (STM32 + MPU6050 + USB HID)

基于 STM32F103C8 + MPU6050 的空中鼠标项目，将 MPU6050 绑在食指上，通过食指运动控制光标。使用 USB HID 协议模拟鼠标，陀螺仪角速度直接映射到光标位移。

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
Core/Src/main.c              — 主程序（校准、数据处理、HID发送）
Core/Src/tim.c               — TIM2 定时器 (1KHz中断，10分频→100Hz采样)
Core/Src/i2c.c               — I2C1 驱动
Core/Src/usart.c             — USART1 调试串口
MDK-ARM/user/MPU6050.c/.h    — MPU6050 驱动（HAL I2C 突发读取）
MDK-ARM/user/MPU6050_Reg.h   — MPU6050 寄存器宏定义
MDK-ARM/user/LVBO.c/.h       — 占位/空壳（预留）
USB_DEVICE/App/usb_device.c  — USB HID 设备初始化
USB_DEVICE/App/usbd_desc.c   — USB 设备描述符
```

## 数据处理流水线

```
TIM2 1KHz中断 → 每10次(~100Hz)置flag
  → 主循环读取MPU6050 (14字节突发, gyro ±500°/s)
  → gyro_raw / 65.6  (LSB→°/s)
  → 减去初始零偏 (50次平均)
  → 方向映射+死区 (±10)
  → USB HID Report [buttons, dx, dy, wheel]
```

### 关键配置

| 参数 | 值 | 含义 |
|------|-----|------|
| 陀螺量程 | ±500 °/s (0x08) | GYRO_CONFIG |
| 加计量程 | ±2g (0x00) | ACCEL_CONFIG |
| 采样率 | 1KHz÷9 ≈ 111Hz | SMPLRT_DIV=0x08 |
| DLPF 带宽 | ~5Hz (0x06) | CONFIG |
| 鼠标更新率 | ~100Hz | TIM2 1ms×10 |
| Z→dx 增益 | 0.75 | 偏航→水平光标 |
| X→dy 增益 | 0.25 | 俯仰→垂直光标 |
| 死区 | ±10 | 抑制微小抖动 |

---

## 待优化问题清单

### 🔴 P0 — 手指运动的不对称补偿（当前开发中）

**问题描述**：MPU6050 绑在食指上，食指绕掌指关节的左右摆动在生物力学上天然不对称——向外展的角速度和幅度通常大于向内收。这导致光标总是偏向运动范围大的那一侧，左右移动体验不均衡。

**讨论日期**：2026-06-03

**解决方案**：**分向灵敏度校准**
- 校准阶段：让用户做全方位手指摆动，记录 X/Y/Z 各轴正负向的最大角速度
- 运行时：根据角速度符号，自动选用对应方向的独立增益
- 效果：将"你的最大摆幅"归一化到"对称的光标速度"，消除天然不对称

**实现要点**：
- 状态机：3 阶段（零偏校准 → 量程采集 → 正常运行）
- 四个方向的独立增益变量（Z正/Z负→dx, X正/X负→dy）
- 改动范围：仅 main.c，不改其他文件

---

### 🟡 P1 — VS Code IntelliSense 头文件找不到

**问题描述**：VS Code 打开项目后，`#include "usb_device.h"` 等头文件报红波浪线，提示"无法打开源文件"。

**根本原因**：`.vscode/c_cpp_properties.json` 配置为 Win32 + MinGW，与 STM32 ARM 项目完全无关。VS Code C/C++ 扩展没有配置正确的 IntelliSense 路径。

**讨论日期**：2026-06-03

**解决方案**：修改 `c_cpp_properties.json`，添加：
- ARM GCC 编译器路径（或无编译器仅 IntelliSense 模式）
- 所有头文件 Include Path：
  ```
  Core/Inc
  USB_DEVICE/App
  USB_DEVICE/Target
  Drivers/STM32F1xx_HAL_Driver/Inc
  Drivers/STM32F1xx_HAL_Driver/Inc/Legacy
  Middlewares/ST/STM32_USB_Device_Library/Core/Inc
  Middlewares/ST/STM32_USB_Device_Library/Class/HID/Inc
  Drivers/CMSIS/Device/ST/STM32F1xx/Include
  Drivers/CMSIS/Include
  MDK-ARM/user
  ```
- 宏定义：`USE_HAL_DRIVER`, `STM32F103xB`

> **注意**：不要在 Keil 项目中删改文件级编译选项（FileOption）——那在 Keil 内部编译是没问题的，只是 VS Code 需要单独配置 IntelliSense 路径。

---

### 🟢 P2 — 细节优化（稍后处理）

| # | 问题 | 位置 | 建议 |
|---|------|------|------|
| 1 | 魔数缺乏注释 (65.6, 0.75, 0.25) | main.c L159-172 | 添加常量宏定义和物理含义说明 |
| 2 | MPU6050 初始化后无稳定延迟 | main.c L114-115 | `MPU6050_Init()` 后加 20-100ms 延时再校准 |
| 3 | 校准循环精度损失 | main.c L121-123 | `Gyro_x/65.6` 循环内做除法引入截断误差，应在累加原始值后再除 |
| 4 | `text_float` 未使用 | main.c L116 | 删除或标记为调试变量 |
| 5 | DLPF 带宽过窄 (5Hz) | MPU6050.c L67 | 空中鼠标对延迟敏感，建议改为 0x04 (21Hz) 或 0x03 (44Hz) |
| 6 | 零偏校准变量名不一致 | main.c L43 | `real_Gyro_dx` 实际存储的是平均值而非增量，建议改名为 `gyro_bias_x` |
| 7 | HAL_Delay 放在外设初始化中间 | main.c L109 | 延时100ms 可移到所有 Init 之后一次完成 |
| 8 | 全局变量过多集中在 main.c | main.c L32-44 | 考虑封装到结构体或单独模块 |

---

## 开发日志

| 日期 | 内容 |
|------|------|
| 2026-05-13 | USB HID 协议通信跑通，TIM 定时器正常，UART 通信正常 |
| 2026-05-14 | MPU6050 I2C 通信正常，加入数据初始零偏校准和死区 |
| 2026-06-03 | 发现食指运动不对称问题，讨论分向灵敏度校准方案 |
| 2026-06-03 | VS Code IntelliSense 配置问题排查，记录修复方法 |
