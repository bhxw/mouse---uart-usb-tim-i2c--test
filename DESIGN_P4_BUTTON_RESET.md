# P4 复位键 (Lift-Recenter) — 设计文档

> **目标读者**：AI 代码助手（指导实现）
> **状态**：设计方案，未实现
> **日期**：2026-06-03
> **依赖**：CubeMX 完成 GPIO 初始化（推荐 EXTI）
> **关联**：[P2 校准架构 V2](DESIGN_P2_CALIBRATION_V2.md) | [P3 左右键](DESIGN_P3_BUTTONS_LR.md)

---

## 1. 需求

一个**复位控制键 (BTN_RESET)**，用于解决长时间使用后光标逐渐偏离的问题。

**交互方式**：长按（>1秒）触发"抬起-复位"动作，模拟真实鼠标被抬起再放下的过程。

**物理鼠标抬起的本质**：
1. 抬起鼠标 → 传感器失焦 → 光标冻结
2. 用户将鼠标挪回舒适位置
3. 放下鼠标 → 传感器从新的物理位置开始追踪 → 光标从原位继续

对于空中鼠标，"抬起"的本质是：**将当前手指姿态重新定义为零点**。光标在屏幕上的位置不变，但手指回到舒适姿态。

## 2. 方案选型

### 2.1 触发方式：长按 vs 短按

| 方案 | 优点 | 缺点 |
|------|------|------|
| 短按立即触发 | 响应快 | 容易误触——手指正常操作中偶尔碰到按键就会触发复位 |
| **长按触发 (>1s)** | 防误触，符合"刻意操作"的意图 | 需要等待 1 秒 |

**选择长按**。复位是有副作用的操作（会短暂冻结光标），不应轻易触发。1 秒是一个清晰的意图表达。

### 2.2 检测方式：EXTI vs 轮询

| 维度 | EXTI | 轮询 (@100Hz) |
|------|------|--------------|
| 初始按下检测延迟 | ~微秒 | ≤10ms |
| 对长按判定的影响 | 几乎无差异 | 几乎无差异 |
| 代码复杂度 | 需要 ISR | 仅需轮询 GPIO |
| 与 P3 左右键一致性 | 一致 | 不一致 |

**选择 EXTI**，与 P3 左右键保持一致的技术路线。不过复位键对延迟不敏感，如果 EXTI 线不够，可降级为纯轮询。

## 3. 硬件约定

CubeMX 配置（开发者在 CubeMX 中完成）：

| 配置项 | 复位键 |
|--------|--------|
| GPIO 模式 | GPIO_Input + Pull-up |
| EXTI 触发 | 双边沿 (Rising + Falling) |
| NVIC 优先级 | 低于 TIM2 |
| 用户标签 | `BTN_RESET` |

CubeMX 生成后 `main.h` 中可用的宏：
```c
#define BTN_RESET_Pin        GPIO_PIN_X
#define BTN_RESET_GPIO_Port  GPIOx
```

**可选**：额外配置一个 LED GPIO（推挽输出）用于指示复位状态。用户标签 `LED_STATUS`。

## 4. 长按状态机

```
                    ┌────────────┐
         下降沿      │   IDLE    │  上升沿 (未进入LIFT)
      ┌─────────────│ (空闲)     │─────────────┐
      │             └────────────┘             │
      ▼                                         ▼
┌──────────────┐                         (忽略，短按)
│ PRESS_SHORT  │  按住计数器 < 1s
│ (疑似短按)    │
└──────┬───────┘
       │ 计数器 >= LONG_PRESS_MS (1000ms)
       ▼
┌──────────────┐
│   LIFT_MODE  │  ← 光标冻结 + 采集零偏数据
│ (抬起模式)    │
└──────┬───────┘
       │ 上升沿 (释放按键)
       ▼
┌──────────────┐
│  RECENTER    │  ← 计算新 bias + 恢复光标
│ (重校准)      │
└──────┬───────┘
       │ 立即
       ▼
     IDLE
```

### 4.1 数据结构

```c
/* 复位键状态 */
typedef enum {
    RESET_IDLE        = 0,   /* 空闲，等待按下 */
    RESET_PRESS_SHORT,       /* 按下但未达长按阈值，等待计时或释放 */
    RESET_LIFT_MODE,         /* 长按确认，光标冻结，采集零偏 */
} ResetState_t;

typedef struct {
    ResetState_t state;         /* 当前状态 */
    uint32_t     press_tick;    /* 按下时刻的 systick (ms) */
    uint8_t      prev_level;    /* 上一帧的电平 (用于轮询消抖+边沿检测) */
    uint8_t      stable_level;  /* 消抖后的稳定电平 */
    
    /* 零偏采集缓冲区 (LIFT_MODE 期间使用) */
    float        gyro_sum_x;    /* X 轴累加 */
    float        gyro_sum_y;    /* Y 轴累加 */
    float        gyro_sum_z;    /* Z 轴累加 */
    uint16_t     sample_count;  /* 采集样本数 */
    
    /* GPIO 信息 */
    GPIO_TypeDef *port;
    uint16_t      pin;
} ResetBtn_t;
```

### 4.2 可配参数

```c
#define RESET_LONG_PRESS_MS   1000    /* 长按判定阈值 (ms) */
#define RESET_DEBOUNCE_MS     20      /* 消抖周期 (ms)，与普通按键一致 */
```

---

## 5. 各阶段详细行为

### 5.1 IDLE → PRESS_SHORT

**触发条件**：检测到下降沿（消抖后确认 GPIO 为 LOW）

**执行动作**：
- `state = RESET_PRESS_SHORT`
- `press_tick = HAL_GetTick()`
- 光标正常工作（尚未冻结——也可能是用户误触短按）

### 5.2 PRESS_SHORT 期间（计数器未达阈值）

**每帧行为**：
- 光标**正常工作**（dx/dy 照常计算和发送）
- 检查是否已达到长按时间：
  - `if (HAL_GetTick() - press_tick >= RESET_LONG_PRESS_MS)` → 进入 LIFT_MODE
- 检查是否已释放（消抖后 GPIO 为 HIGH）：
  - 若释放 → 回到 IDLE（这是一次短按，当前版本不绑定功能；未来可映射为中键或 DPI 切换）

**设计要点**：在确认长按之前不冻结光标。这样即使按键灵敏度偏高导致偶尔触发下降沿，用户体验也只是光标正常工作 1 秒后冻结——用户会意识到并按得更用力/重新按。

### 5.3 LIFT_MODE（长按确认后，按住期间）

**进入动作**：
- `state = RESET_LIFT_MODE`
- 清零采集缓冲区：`gyro_sum_x/y/z = 0`, `sample_count = 0`
- 可选：点亮 LED 指示"抬起模式已激活"
- 可选：串口打印 `"Reset: LIFT — reposition finger"`

**每帧行为**：

1. **MPU6050 读取照常进行**（传感器数据必须继续流动）

2. **去零偏后的角速度累加**（用当前 bias）：
   ```c
   gyro_sum_x += gyro_x_dps;  // 已经去偏置的角度速
   gyro_sum_y += gyro_y_dps;
   gyro_sum_z += gyro_z_dps;
   sample_count++;
   ```

3. **光标冻结 — 不发送位移数据**：
   ```c
   /* LIFT_MODE: 仅报告按键状态，dx/dy 强制为 0 */
   mouseReport[1] = 0;
   mouseReport[2] = 0;
   /* 仅在 buttons 变化时发送 HID 报告，避免空报告洪泛 */
   if (buttons_changed) {
       USBD_HID_SendReport(&hUsbDeviceFS, (uint8_t*)mouseReport, sizeof(mouseReport));
   }
   ```

4. **检查释放**：消抖后 GPIO 为 HIGH → 转入 RECENTER

**用户体验**：长按 1 秒后光标突然"冻住"，用户自然意识到可以重新摆正手指。LED 指示强化这一反馈。

### 5.4 RECENTER（释放按键）

**触发条件**：在 LIFT_MODE 中检测到上升沿（消抖后确认释放）

**执行动作**：

```c
/* 计算 LIFT 期间的平均角速度（即新手指姿态下的"零偏误差"） */
if (sample_count > 10) {  /* 至少有 100ms 的数据 */
    float lift_avg_x = gyro_sum_x / (float)sample_count;
    float lift_avg_y = gyro_sum_y / (float)sample_count;
    float lift_avg_z = gyro_sum_z / (float)sample_count;
    
    /* 将平均角速度视为"当前姿态相对于理想零点的偏差"，修正 bias */
    bias_x += lift_avg_x;
    bias_y += lift_avg_y;
    bias_z += lift_avg_z;
    
    printf("Reset: bias adjusted by X=%.2f Y=%.2f Z=%.2f dps\r\n",
           lift_avg_x, lift_avg_y, lift_avg_z);
}
```

**设计原理**：
- LIFT_MODE 期间，用户将手指移到舒适位置并保持静止
- `gyro_x_dps`（去偏置后的角速度）在静止时应为 0
- 实际非 0 说明当前 bias 已偏离真实零偏
- LIFT 期间的平均值 = 当前 bias 的误差量
- 修正：`bias_new = bias_old + error`
- 修正后，在新的手指位置，`gyro_x_dps_new = gyro_raw/SCALE - bias_new ≈ 0`

**转入 IDLE**：
- `state = RESET_IDLE`
- 清除采集缓冲区
- 可选：LED 熄灭
- 光标立即恢复追踪（从新 bias 下）
- 如果有 P2 的亚像素累加器，**不清除 accum**（保持光标屏幕位置连续性）

### 5.5 伪代码总览

```c
void ResetBtn_Poll(ResetBtn_t *btn)
{
    /* 第1步：消抖 + 边沿检测 */
    uint8_t raw_level = (HAL_GPIO_ReadPin(btn->port, btn->pin) == GPIO_PIN_RESET) ? 0 : 1;
    
    /* 简易消抖：电平变化后需持续 DEBOUNCE_MS 才接受 */
    if (raw_level != btn->prev_level) {
        btn->press_tick = HAL_GetTick();  /* 复用 press_tick 做消抖计时 */
        btn->prev_level = raw_level;
        return;  /* 等待下一帧确认 */
    }
    if (HAL_GetTick() - btn->press_tick < RESET_DEBOUNCE_MS) {
        return;  /* 消抖期内，保持当前状态 */
    }
    /* 消抖通过，stable_level 更新 */
    uint8_t prev_stable = btn->stable_level;
    btn->stable_level = raw_level;
    uint8_t falling_edge  = (prev_stable == 1 && btn->stable_level == 0);
    uint8_t rising_edge   = (prev_stable == 0 && btn->stable_level == 1);
    
    /* 第2步：状态机 */
    switch (btn->state) {
        
    case RESET_IDLE:
        if (falling_edge) {
            btn->state = RESET_PRESS_SHORT;
            btn->press_tick = HAL_GetTick();  /* 记录按下时刻 */
        }
        break;
        
    case RESET_PRESS_SHORT:
        if (rising_edge) {
            /* 短按释放，未达长按阈值 — 当前无功能，可扩展 */
            btn->state = RESET_IDLE;
        } else if (HAL_GetTick() - btn->press_tick >= RESET_LONG_PRESS_MS) {
            /* 长按确认 → 进入抬起模式 */
            btn->state = RESET_LIFT_MODE;
            btn->gyro_sum_x = 0.0f;
            btn->gyro_sum_y = 0.0f;
            btn->gyro_sum_z = 0.0f;
            btn->sample_count = 0;
            printf("Reset: LIFT — reposition finger now\r\n");
        }
        break;
        
    case RESET_LIFT_MODE:
        /* 累加当前帧的角速度（由主循环调用者传入或直接访问全局变量） */
        btn->gyro_sum_x += gyro_x_dps;
        btn->gyro_sum_y += gyro_y_dps;
        btn->gyro_sum_z += gyro_z_dps;
        btn->sample_count++;
        
        if (rising_edge) {
            /* 释放 → 修正 bias */
            if (btn->sample_count > 10) {
                bias_x += btn->gyro_sum_x / (float)btn->sample_count;
                bias_y += btn->gyro_sum_y / (float)btn->sample_count;
                bias_z += btn->gyro_sum_z / (float)btn->sample_count;
                printf("Reset: recenter done, bias adjusted\r\n");
            }
            btn->state = RESET_IDLE;
        }
        break;
    }
}

/* 查询是否处于 LIFT_MODE（主循环用此函数决定是否发送 dx/dy） */
uint8_t ResetBtn_InLiftMode(const ResetBtn_t *btn) {
    return (btn->state == RESET_LIFT_MODE) ? 1 : 0;
}
```

---

## 6. 与主循环的集成

```
main while(1):
  if flag_mpu6050:
    ├─ MPU6050_GetData()
    ├─ 去零偏 → gyro_x_dps, gyro_y_dps, gyro_z_dps
    │
    ├─ ResetBtn_Poll(&btn_reset)          ← 复位键状态机
    │
    ├─ if ResetBtn_InLiftMode(&btn_reset):
    │     dx = 0; dy = 0;                 ← 光标冻结
    │     // 仅按键变化时发 HID
    │  else:
    │     正常计算 dx, dy (分向增益 + 弹道 + 亚像素累加)
    │
    ├─ 组装 mouseReport[0] (buttons)
    └─ if dx||dy||buttons_changed → USBD_HID_SendReport
```

---

## 7. 边界条件处理

### 7.1 LIFT_MODE 期间用户继续移动手指
这是**预期行为**——用户正在将手指移到舒适位置。LIFT_MODE 期间累加角速度正是为了捕获"新姿态下的偏移量"。用户移动越少、静止越久，采集的 bias 修正越精确。

**增强**：可在 LIFT_MODE 中加一个 0.5 秒的最小采集时间，确保用户有足够时间摆正手指。

```c
#define RESET_LIFT_MIN_MS   500   /* LIFT 模式最短采集时间 */
```
在释放时检查 `sample_count * 10ms >= RESET_LIFT_MIN_MS`，不满足则丢弃本次采集（用户可能误操作，太快释放）。

### 7.2 在 LIFT_MODE 期间用户再次按下其他按键
左右键应**正常工作**。`mouseReport[0]` 中的 buttons 位正常更新，即使 dx/dy=0。这样用户在复位时可以正常点击——比如在拖拽操作中途复位。

### 7.3 连续两次长按
如果在 LIFT_MODE 期间用户没有释放而是继续按住很久，状态机保持 LIFT_MODE，持续累加。释放时用全部样本计算修正。

如果释放后立即再次长按：状态机已回到 IDLE，新一轮流程正常启动。两次修正叠加也不会有问题（EMA 性质）。

### 7.4 bias 修正的安全边界
防止异常修正导致 bias 失控：

```c
#define BIAS_MAX_ABS    10.0f    /* bias 绝对值上限 (°/s) */
#define BIAS_CORR_MAX   5.0f     /* 单次修正量上限 (°/s) */

float correction = avg_gyro_during_lift;
if (correction >  BIAS_CORR_MAX) correction =  BIAS_CORR_MAX;
if (correction < -BIAS_CORR_MAX) correction = -BIAS_CORR_MAX;

bias += correction;
if (bias >  BIAS_MAX_ABS) bias =  BIAS_MAX_ABS;
if (bias < -BIAS_MAX_ABS) bias = -BIAS_MAX_ABS;
```

---

## 8. 可选增强

### 8.1 LED 状态指示

| 状态 | LED 行为 |
|------|---------|
| 正常运行 | 灭 |
| PRESS_SHORT | 灭（等待确认长按） |
| LIFT_MODE | 快闪（200ms 周期），提示用户可重新摆正手指 |
| RECENTER 完成 | 长亮 300ms 后熄灭 |

### 8.2 短按功能映射

短按（<1s 释放）可映射为：
- **中键**（`mouseReport[0] |= 0x04`）：适合浏览器滚轮点击
- **DPI/灵敏度切换**：循环切换 `TARGET_SPEED` 预设值
- **当前版本：无功能**（保持简洁）

---

## 9. 与 P2 校准架构的关系

| P2 组件 | 与本次互动的处理 |
|---------|----------------|
| 亚像素累加器 (`accum_x/y`) | LIFT_MODE 期间**不清除**，保持连续性 |
| 偏置 EMA 在线跟踪 | LIFT_MODE 期间**暂停**（用户主动移动手指，不是静止） |
| 积分抗漂 (`net_disp`) | LIFT_MODE 期间**暂停累加**，退出 LIFT 后**清零**（人为修正了 bias） |
| 弹道加速 | LIFT_MODE 期间不经过此路径（dx/dy 直接=0） |
| 出厂默认 gain | 不受影响 |

---

## 10. 验证标准

| 测试 | 通过标准 |
|------|---------|
| 短按无反应 | <1s 按下释放，光标正常工作，不触发复位 |
| 长按冻结 | 按住 >1s，光标冻结，LED 闪烁（若有） |
| 复位修正 | 故意偏转手指→长按→摆正→释放，光标不再漂移 |
| 光标连续性 | 复位前后，光标在屏幕上的位置不变（不跳） |
| 按键穿透 | LIFT_MODE 期间按左右键，PC 端正常收到点击 |
| 连续复位 | 连续执行 3 次复位操作，bias 不失控 |
| 释放前移动 | LIFT_MODE 中移动手指再释放，bias 修正正确 |

---

## 11. 代码插入位置

| 代码块 | 文件 | 插入区域 |
|--------|------|---------|
| `ResetState_t` 枚举 + `ResetBtn_t` 结构体 | `main.c` | `/* USER CODE BEGIN PTD */` |
| `#define RESET_LONG_PRESS_MS` 等宏 + 函数声明 | `main.c` | `/* USER CODE BEGIN PFP */` |
| `btn_reset` 全局变量 | `main.c` | `/* USER CODE BEGIN PV */` |
| `ResetBtn_Poll()`, `ResetBtn_InLiftMode()` 实现 | `main.c` | `/* USER CODE BEGIN 4 */` |
| `HAL_GPIO_EXTI_Callback()` 追加 BTN_RESET | `main.c` | `/* USER CODE BEGIN 4 */` |
| 主循环：LIFT_MODE 判断 + dx/dy 分支 | `main.c` | `/* USER CODE BEGIN WHILE */` |
| 积分抗漂/EMA 的 LIFT 期间暂停逻辑 | `main.c` | `/* USER CODE BEGIN WHILE */` (与 P2 联调时加入) |

---

> **版本**: v1.0 | **下一步**: 开发者在 CubeMX 中配置 GPIO + EXTI 后，AI 按本文档实现代码
