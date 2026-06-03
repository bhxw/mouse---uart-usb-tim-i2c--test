## 对话概述 (2026-06-03)

### 项目
STM32F103C8 + MPU6050 空中鼠标。MPU6050 绑在右手食指，USB HID 协议模拟鼠标，陀螺仪角速度映射光标位移。Keil MDK-ARM v5 编译，VS Code 编辑。

### 已完成的改动

**1. P1 修复 — VS Code IntelliSense (`c_cpp_properties.json`)**
- 原因：配置文件用了 Win32+MinGW，与 ARM 项目无关
- 修复：写入正确的 includePath（8个路径）、defines（`USE_HAL_DRIVER;STM32F103xB`）、compilerPath 指向 MinGW（为 `stdio.h`）

**2. P0 实现 — 分向灵敏度校准 (`main.c`)**
- 问题：食指左右摆幅不对称，光标总偏一边
- 方案：三阶段状态机（CALIB_ZERO → CALIB_RANGE → RUNNING）
  - Phase0: 静止采集零偏（50样本，原始值累加后一次除，避免精度损失）
  - Phase1: 3秒全方向摆动，记录 X/Z 正负向最大角速度
  - Phase2: 四个方向独立增益 = TARGET_SPEED / max，死区 3°/s
- 可调宏：`CALIB_RANGE_SAMPLES`(300), `TARGET_SPEED`(25.0), `DEAD_ZONE_DPS`(3.0)
- 调试输出：USART1 115200 可看到校准过程

### 待处理（P2 细节优化，未实施）
- DLPF 5Hz 带宽偏窄，建议改 21Hz 或 44Hz（减低延迟）
- MPU6050 初始化后 HAL_Delay(50) 已加入
- LVBO.c/.h 是空壳占位文件
- 零偏校准数学修复（原始值累加后一次除）已随 P0 一并解决
- 魔数已用 `GYRO_SCALE`、`TARGET_SPEED` 等宏替代

### 下一步可能的方向
- 实测 Phase1 校准效果，微调 TARGET_SPEED 和 DEAD_ZONE_DPS
- 尝试调整 DLPF 减少光标延迟感
- 如果竖直方向（X轴→dy）不对称也明显，当前校准已自动覆盖
- 考虑添加 LED 指示校准状态 / 按键手动触发重校准
