# Air Mouse — 空中鼠标 (STM32 + MPU6050 + USB HID)

基于 STM32F103C8 + MPU6050 的空中鼠标，MPU6050 绑在右手食指上，通过食指运动控制光标。USB HID 协议模拟鼠标，陀螺仪角速度直接映射到光标位移。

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
Core/Src/main.c              — 主程序（3阶段校准、分向增益、HID发送）
Core/Src/tim.c               — TIM2 定时器 (1KHz中断，10分频→100Hz采样)
Core/Src/i2c.c               — I2C1 驱动
Core/Src/usart.c             — USART1 调试串口
MDK-ARM/user/MPU6050.c/.h    — MPU6050 驱动（HAL I2C 突发读取）
MDK-ARM/user/MPU6050_Reg.h   — MPU6050 寄存器宏定义
MDK-ARM/user/LVBO.c/.h       — 占位/空壳（预留）
USB_DEVICE/App/usb_device.c  — USB HID 设备初始化
USB_DEVICE/App/usbd_desc.c   — USB 设备描述符
```

## 校准流水线 (已实现)

```
上电 → Phase0: 静止50样本零偏采集
     → Phase1: 3秒全方向摆动，记录 X/Z 正负向最大角速度
     → Phase2: 四方向独立增益运行

运行时:
  TIM2 1KHz → 每10次(~100Hz)置flag
    → MPU6050 14字节突发读取
    → gyro_raw / 65.6 - bias → °/s
    → 按符号选增益 (gain_Z+/Z-/X+/X-) = TARGET_SPEED / 对应max
    → 死区 3°/s
    → USB HID Report [buttons, dx, dy, wheel]
```

### 可调参数 (main.c 宏定义)

| 宏 | 默认值 | 含义 |
|----|--------|------|
| `CALIB_RANGE_SAMPLES` | 300 | 量程校准时长 (~3s @100Hz) |
| `TARGET_SPEED` | 25.0 | 最大摆幅映射到的光标速度 |
| `DEAD_ZONE_DPS` | 3.0 | 角速度死区 (°/s) |
| `GYRO_SCALE` | 65.6f | ±500°/s 量程灵敏度 |

### 关键配置

| 参数 | 值 | 含义 |
|------|-----|------|
| 陀螺量程 | ±500 °/s (0x08) | GYRO_CONFIG |
| 加计量程 | ±2g (0x00) | ACCEL_CONFIG |
| 采样率 | 1KHz÷9 ≈ 111Hz | SMPLRT_DIV=0x08 |
| DLPF 带宽 | ~5Hz (0x06) | CONFIG |

---

## 问题清单

### ✅ P0 — 手指运动不对称补偿 (已实现, 2026-06-03)

分向灵敏度校准：Phase0 零偏 + Phase1 量程采集 + Phase2 四方向独立增益。
每个方向的最大角速度归一化到相同 `TARGET_SPEED`，消除食指生物力学不对称。

### ✅ P1 — VS Code IntelliSense 头文件报错 (已修复, 2026-06-03)

修改 `.vscode/c_cpp_properties.json`，配置 STM32 项目的 8 个 includePath +
`USE_HAL_DRIVER;STM32F103xB` 宏，compilerPath 指向 MinGW 解决 `stdio.h`。

### 🟢 P2 — 待处理细节

| # | 问题 | 位置 | 建议 |
|---|------|------|------|
| 1 | DLPF 带宽过窄 (5Hz) | MPU6050.c L67 | 空中鼠标对延迟敏感，建议改为 0x04 (21Hz) 或 0x03 (44Hz) |
| 2 | LVBO.c/.h 空壳占位 | MDK-ARM/user/ | 清理无用文件或实现功能 |
| 3 | HAL_Delay(100) 在 HAL_Init 中间 | main.c | 可选移到所有 Init 之后 |

---

## 开发日志

| 日期 | 内容 |
|------|------|
| 2026-05-13 | USB HID 协议通信跑通，TIM 定时器正常，UART 通信正常 |
| 2026-05-14 | MPU6050 I2C 通信正常，加入数据初始零偏校准和死区 |
| 2026-06-03 | P0: 实现分向灵敏度校准（3阶段状态机） |
| 2026-06-03 | P1: 修复 VS Code IntelliSense 配置 |
| 2026-06-03 | 修复零偏校准精度（原始值累加后一次除）、添加 MPU6050 上电稳定延时、魔数宏化 |

---

> 新对话快速恢复上下文：阅读 `SESSION_SUMMARY.md`
