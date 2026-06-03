# P3 左右键 — 设计文档

> **目标读者**：AI 代码助手（指导实现）
> **状态**：设计方案，未实现
> **日期**：2026-06-03
> **依赖**：CubeMX 完成 GPIO 初始化（EXTI 配置）
> **关联**：[P2 校准架构 V2](DESIGN_P2_CALIBRATION_V2.md) | [P4 复位键](DESIGN_P4_BUTTON_RESET.md)

---

## 1. 需求

- 两个物理按键：**左键 (BTN_LEFT)**、**右键 (BTN_RIGHT)**
- 按下时触发 HID 鼠标左/右键报告
- 要求低延迟，不能漏掉短促点击（~50ms）
- GPIO 初始化由 CubeMX 完成，本方案仅关注按键逻辑

## 2. 方案选型：EXTI vs 轮询

| 维度 | EXTI 中断 | GPIO 轮询 (@100Hz) |
|------|-----------|-------------------|
| 最短可捕获点击 | ~微秒（中断响应） | 10ms（两次轮询间隔） |
| 50ms 短点击 | 稳定捕获 | 可能漏掉（极端情况下两帧之间完成按下+释放） |
| CPU 开销 | 仅电平变化时进入 ISR | 每帧读 GPIO |
| 代码复杂度 | ISR + 消抖状态机 | 消抖计数器 |
| STM32F103 资源 | 16 条 EXTI 线，充足 | 无额外资源占用 |

**结论：使用 EXTI 中断**。鼠标按键对延迟敏感，EXTI 是嵌入式鼠标的标准方案。

## 3. 硬件约定

CubeMX 需配置以下内容（开发者在 CubeMX 中完成）：

| 配置项 | 左键 | 右键 |
|--------|------|------|
| GPIO 模式 | GPIO_Input + Pull-up | GPIO_Input + Pull-up |
| EXTI 触发 | 双边沿 (Rising + Falling) | 双边沿 (Rising + Falling) |
| NVIC 优先级 | 低于 TIM2 (采样定时器) | 同左键 |
| 用户标签 | `BTN_LEFT` | `BTN_RIGHT` |

CubeMX 生成代码后，`main.h` 中将有以下宏（名称取决于用户在 CubeMX 中设置的 label）：
```c
#define BTN_LEFT_Pin        GPIO_PIN_X
#define BTN_LEFT_GPIO_Port  GPIOx
#define BTN_RIGHT_Pin       GPIO_PIN_Y
#define BTN_RIGHT_GPIO_Port  GPIOy
```

**引脚建议**：PB3/PB4/PB5/PB6 已被 I2C1 占用，PA9/PA10 被 USART1 占用，PA11/PA12 被 USB 占用。可用引脚包括 **PA0-PA7**、**PB0-PB1**、**PB8-PB15**、**PC13-PC15**。

## 4. 软件架构

### 4.1 消抖状态机

每个按键一个独立的状态机，结构完全相同：

```
                    ┌─────────────┐
         电平变化    │   IDLE      │  电平变化
      ┌─────────────│  (稳定态)    │─────────────┐
      │             └─────────────┘             │
      ▼                                         ▼
┌──────────┐                             ┌──────────┐
│ FALLING  │  消抖定时器到期             │ RISING   │
│ (疑似按下)│────────────────▶           │ (疑似释放)│
│          │  确认为"按下"               │          │
└──────────┘                             └──────────┘
      │                                         │
      │  消抖期内再次翻转                        │  消抖期内再次翻转
      │  (抖动噪声)                              │  (抖动噪声)
      └────────▶ 回到 IDLE              ◀────────┘
```

### 4.2 数据结构

```c
/* 按键消抖状态机 */
typedef enum {
    BTN_IDLE    = 0,   /* 稳定态，等待边沿 */
    BTN_FALLING,       /* 检测到下降沿，消抖中 → 确认按下 */
    BTN_RISING         /* 检测到上升沿，消抖中 → 确认释放 */
} BtnDebounceState_t;

typedef struct {
    BtnDebounceState_t state;       /* 当前消抖状态 */
    uint32_t           debounce_ms; /* 消抖开始时的 systick (ms) */
    uint8_t            pressed;     /* 消抖后确认的稳定状态: 0=释放, 1=按下 */
    GPIO_TypeDef      *port;        /* GPIO 端口 */
    uint16_t           pin;         /* GPIO 引脚 */
    uint8_t            hid_bit;     /* HID 报告字节中对应的 bit */
} Button_t;
```

### 4.3 消抖参数

```c
#define BTN_DEBOUNCE_MS   20   /* 消抖窗口 (ms)，机械按键典型值 10-30ms */
```

20ms 足够滤除机械触点抖动，同时不会让用户感到延迟。

### 4.4 函数接口

```c
/* 初始化按键（在 main() 初始化阶段调用） */
void Button_Init(Button_t *btn, GPIO_TypeDef *port, uint16_t pin, uint8_t hid_bit);

/* EXTI 中断回调中调用（HAL_GPIO_EXTI_Callback 内部） */
void Button_EXTI_Handler(Button_t *btn);

/* 主循环中每个采样周期调用一次（100Hz），处理消抖状态机 */
void Button_Poll(Button_t *btn);

/* 获取当前稳定按下状态（供 HID 报告使用） */
static inline uint8_t Button_IsPressed(const Button_t *btn) {
    return btn->pressed;
}
```

### 4.5 与 HID 报告的集成

在 `main.c` 的 RUNNING 模式下，构建 HID 报告时：

```c
/* 组装 buttons 字节 */
mouseReport[0] = 0x00;
if (Button_IsPressed(&btn_left))  mouseReport[0] |= 0x01;   /* Bit0: 左键 */
if (Button_IsPressed(&btn_right)) mouseReport[0] |= 0x02;   /* Bit1: 右键 */

/* dx, dy 照常计算... */

/* 发送 HID 报告 — 即使没有光标位移，按键状态变化也必须发送 */
if (dx != 0 || dy != 0 || buttons_changed) {
    mouseReport[1] = dx;
    mouseReport[2] = dy;
    USBD_HID_SendReport(&hUsbDeviceFS, (uint8_t*)mouseReport, sizeof(mouseReport));
}
```

**关键点**：按键状态变化时必须立即发送 HID 报告，即使光标没有位移。否则 PC 端不会收到点击事件。

### 4.6 按键变化检测

```c
static uint8_t prev_buttons = 0x00;

/* 每帧检查 */
uint8_t cur_buttons = mouseReport[0];
uint8_t buttons_changed = (cur_buttons != prev_buttons);
prev_buttons = cur_buttons;
```

---

## 5. 执行流程

### 5.1 ISR 路径 (极短，仅记录时间 + 触发状态机)

```c
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    /* 判断是哪个按键触发的 EXTI，调用对应 handler */
    if (GPIO_Pin == BTN_LEFT_Pin) {
        Button_EXTI_Handler(&btn_left);
    } else if (GPIO_Pin == BTN_RIGHT_Pin) {
        Button_EXTI_Handler(&btn_right);
    }
    /* 注意：不要在 ISR 中读 GPIO（电平可能还在抖动） */
    /* 消抖逻辑在 Button_Poll() 中处理 */
}
```

### 5.2 消抖逻辑 (`Button_Poll`, 主循环中调用)

```
每帧 (100Hz):
  switch (btn.state):
    
    case BTN_IDLE:
      // 稳定态，等待 EXT I触发（由 ISR 置状态）
      break;
    
    case BTN_FALLING:
      if (HAL_GetTick() - btn.debounce_ms >= BTN_DEBOUNCE_MS):
        // 消抖期满，读取 GPIO 确认
        if (GPIO 读为 LOW):
          btn.pressed = 1;        // 确认按下
          btn.state = BTN_IDLE;   // 回到稳定态
        else:
          // 抖动噪声，视为误触发
          btn.state = BTN_IDLE;
      break;
    
    case BTN_RISING:
      if (HAL_GetTick() - btn.debounce_ms >= BTN_DEBOUNCE_MS):
        if (GPIO 读为 HIGH):
          btn.pressed = 0;        // 确认释放
          btn.state = BTN_IDLE;
        else:
          btn.state = BTN_IDLE;   // 噪声
      break;
```

### 5.3 EXTI Handler (`Button_EXTI_Handler`)

```c
void Button_EXTI_Handler(Button_t *btn)
{
    /* 读取当前 GPIO 电平 */
    uint8_t level = (HAL_GPIO_ReadPin(btn->port, btn->pin) == GPIO_PIN_RESET) ? 0 : 1;
    
    /* 仅当电平变化与当前稳定状态不一致时才处理 */
    if (level == btn->pressed) {
        return;  // 与稳定态相同，忽略
    }
    
    /* 启动/重启消抖 */
    btn->debounce_ms = HAL_GetTick();
    
    if (level == 0) {
        btn->state = BTN_FALLING;   // 疑似按下
    } else {
        btn->state = BTN_RISING;    // 疑似释放
    }
}
```

---

## 6. 主循环时序

```
TIM2 中断 (1KHz)
  └─ 10分频 → 每 10ms 置 flag_mpu6050

main while(1):
  if flag_mpu6050:
    ├─ MPU6050_GetData()
    ├─ Button_Poll(&btn_left)        ← 消抖状态机推进
    ├─ Button_Poll(&btn_right)       ← 消抖状态机推进
    ├─ 计算 dx, dy
    ├─ 组装 mouseReport[0] (从 btn_left.pressed, btn_right.pressed)
    ├─ 判断 buttons_changed
    └─ if dx||dy||buttons_changed → USBD_HID_SendReport
```

**时序分析**：
- 按键被按下 → EXTI ISR 触发（~μs 延迟）→ 下一帧 (最多 10ms) 消抖状态机推进 → 消抖期满 (20ms) 后确认按下
- 最坏情况下从按下到确认：10ms (帧等待) + 20ms (消抖) = 30ms
- 这足够低，用户体感是即时响应

---

## 7. 注意事项

1. **ISR 中不要做消抖**：ISR 仅记录时间戳和触发状态，消抖逻辑放在主循环的 `Button_Poll()` 中。这样 ISR 执行时间 <1μs。

2. **双边沿 EXTI**：CubeMX 中配置为双边沿触发。这是因为需要检测按下（下降沿）和释放（上升沿）两个事件。

3. **`HAL_GetTick()` 要求**：依赖 SysTick 中断正常运行。HAL 库默认 1ms tick，足够消抖精度。

4. **buttons_changed 的发送时机**：按键变化时 HID 报告**必须**立即发送。不能等到有光标位移时才发——否则"只点不移动"的操作无效。

5. **消抖期内的抖动**：如果在 FALLING/RISING 状态期间又收到新的 EXTI，`Button_EXTI_Handler` 会检测到电平与 `pressed` 相同（因为消抖未完成，状态还没更新），此时直接 return 忽略。这种处理方式简洁有效。

6. **静态内存**：`Button_t` 结构体作为全局变量或 static 变量，不动态分配。

7. **CubeMX 重新生成**：代码放在 `USER CODE` 区域（`/* USER CODE BEGIN/END */` 之间），CubeMX 重新生成时不会被覆盖。具体插入位置见 §8。

---

## 8. 代码插入位置

| 代码块 | 文件 | 插入区域 |
|--------|------|---------|
| `BtnDebounceState_t` 枚举 + `Button_t` 结构体 | `main.c` | `/* USER CODE BEGIN PTD */` |
| `#define BTN_DEBOUNCE_MS` + 函数声明 | `main.c` | `/* USER CODE BEGIN PFP */` |
| `btn_left`, `btn_right` 全局变量 | `main.c` | `/* USER CODE BEGIN PV */` |
| `Button_Init()`, `Button_EXTI_Handler()`, `Button_Poll()`, `Button_IsPressed()` 实现 | `main.c` | `/* USER CODE BEGIN 4 */` |
| 初始化调用 `Button_Init()` | `main.c` | `/* USER CODE BEGIN 2 */` (在 MPU6050 初始化之后) |
| `HAL_GPIO_EXTI_Callback()` 重写 | `main.c` | `/* USER CODE BEGIN 4 */` |
| 主循环：`Button_Poll()` + buttons 组装 | `main.c` | `/* USER CODE BEGIN WHILE */` 内部的 RUNNING case |

---

## 9. 验证标准

| 测试 | 通过标准 |
|------|---------|
| 短点击 | 快速点击（<50ms 按下即放），PC 端稳定收到一次按下+释放 |
| 长按 | 按住不放，PC 端持续收到按键按下（不闪烁、不重复触发） |
| 消抖 | 用示波器确认 GPIO 有抖动（~1-5ms），但 HID 报告无抖动 |
| 双键同时 | 同时按下左右键，HID 报告 bit0 和 bit1 同时置位 |
| 无位移点击 | 仅点击不移动手指，PC 端收到点击事件（光标不移动） |
| 点击+拖动 | 按住左键同时移动手指，PC 端实现拖拽操作 |

---

## 10. 依赖关系

```
本方案 (P3)
  ├─ 依赖: CubeMX 完成 EXTI GPIO 初始化 (开发者手动操作)
  ├─ 依赖: main.c 中 TIM2 采样循环正常运行
  ├─ 不依赖: P2 校准架构改动 (可与 P3 独立实现/测试)
  └─ 被依赖: P4 复位键 (共享 Button_t 结构体设计思路，但独立实现)
```

---

> **版本**: v1.0 | **下一步**: 开发者在 CubeMX 中配置 GPIO + EXTI 后，AI 按本文档实现代码
