/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "usb_device.h"
#include "gpio.h"
#include "stdio.h"
#include "mpu6050.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <math.h>      /* sqrtf() for ballistics */

/* ===== 空中鼠标 P2 V2 — 弹道加速 + 亚像素 + 自动静止检测 ===== */

/* ---- 系统状态 ---- */
typedef enum {
    SYS_INIT = 0,      /* 自动静止检测 + 零偏采集 */
    SYS_RUNNING        /* 正常运行 */
} SysState_t;

/* ---- 外设句柄 & 传感器原始数据 ---- */
uint8_t       mouseReport[4] = {0};
extern USBD_HandleTypeDef hUsbDeviceFS;
int16_t       Acc_x  = 0, Acc_y  = 0, Acc_z  = 0;
int16_t       Gyro_x = 0, Gyro_y = 0, Gyro_z = 0;
uint8_t       flag_mpu6050 = 0;

/* ---- 校准参数 ---- */
float         bias_x = 0.0f, bias_y = 0.0f, bias_z = 0.0f;  /* 零偏 (°/s) */

/* 分方向增益: 出厂默认 (右利手食指生物力学经验值) */
float         gain_z_pos = 0.60f, gain_z_neg = 0.90f;  /* 右/左 (左收1.5x补偿) */
float         gain_x_pos = 0.30f, gain_x_neg = 0.30f;  /* 上/下 */

/* ---- 实时角速度 (°/s)，去零偏后 ---- */
float         gyro_x_dps = 0.0f, gyro_y_dps = 0.0f, gyro_z_dps = 0.0f;

/* ---- 亚像素累加器 (分数保持，消除量化不对称) ---- */
static float  accum_x = 0.0f, accum_y = 0.0f;

/* ---- 积分抗漂 ---- */
static float  net_disp_x = 0.0f, net_disp_y = 0.0f;
static uint16_t drift_timer = 0;

/* ---- 可变参数宏 ---- */
#define GYRO_SCALE            65.6f   /* MPU6050 ±500°/s 量程灵敏度 */
#define DEAD_ZONE_DPS         4.0f    /* 陀螺级死区 (°/s)，微量零偏残余不累积 */

/* 出厂默认增益 (可调) */
#define GAIN_Z_POS_DEFAULT    0.60f   /* 右摆：食指外展，幅度大速度快 */
#define GAIN_Z_NEG_DEFAULT    0.90f   /* 左摆：食指内收，1.5x 补偿不对称 */
#define GAIN_X_POS_DEFAULT    0.30f   /* 上摆 */
#define GAIN_X_NEG_DEFAULT    0.30f   /* 下摆 */

/* 指针弹道加速 */
#define BALLISTIC_THRESH      20.0f   /* 精密区上限 (°/s) */
#define BALLISTIC_SCALE       0.6f    /* 弹道区缩放 (EXP固定1.5 → x*sqrtf(x)) */

/* 自动静止检测 (上电初始化) */
#define STILL_VAR_WINDOW      20      /* 方差窗口 (样本数) */
#define STILL_VAR_THRESH      0.5f    /* 静止方差阈值 (°²/s²) */
#define ZERO_SAMPLES          100     /* 零偏采集样本数 (~1秒 @100Hz) */
#define ZERO_TIMEOUT          500     /* 静止等待超时 (帧数，~5秒) */

/* 在线偏置跟踪 */
#define BIAS_EMA_ALPHA        0.999f  /* EMA 系数 (τ ≈ 10秒 @100Hz) */
#define BIAS_STILL_WINDOW     30      /* 连续静止帧数 */
#define BIAS_STILL_VAR        0.3f    /* 在线静止判定 (°²/s²) */

/* 积分抗漂 (安全网) */
#define ANTI_DRIFT_WINDOW     500     /* 结算周期 (帧数，~5秒) */
#define ANTI_DRIFT_THRESH     50.0f   /* 触发阈值 (累计像素) */
#define ANTI_DRIFT_K          0.001f  /* 纠正增益 (°/s per px) */

/* ---- 方差跟踪器 (O(1) 滑动窗口) ---- */
typedef struct {
    float buf[STILL_VAR_WINDOW];
    float sum;
    float sum_sq;
    uint8_t idx;
    uint8_t count;
} VarTracker_t;

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
static SysState_t sys_state = SYS_INIT;
static uint8_t   init_substate = 0;   /* 0=等待静止, 1=收集中 */
static uint16_t  init_cnt = 0;
static uint16_t  init_timeout = 0;
static int32_t   init_sum_x = 0, init_sum_y = 0, init_sum_z = 0;
static VarTracker_t vt_x, vt_y, vt_z;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static float apply_ballistics(float omega);
static void  VarTracker_Init(VarTracker_t *vt);
static void  VarTracker_Push(VarTracker_t *vt, float val);
static float VarTracker_Variance(VarTracker_t *vt);
static uint8_t VarTracker_IsStill(VarTracker_t *vt);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* ---- 方差跟踪器实现 ---- */
static void VarTracker_Init(VarTracker_t *vt)
{
    vt->sum   = 0.0f;
    vt->sum_sq = 0.0f;
    vt->idx   = 0;
    vt->count = 0;
}

static void VarTracker_Push(VarTracker_t *vt, float val)
{
    if (vt->count >= STILL_VAR_WINDOW) {
        float old = vt->buf[vt->idx];
        vt->sum   -= old;
        vt->sum_sq -= old * old;
        vt->count--;
    }
    vt->buf[vt->idx] = val;
    vt->sum   += val;
    vt->sum_sq += val * val;
    vt->idx = (vt->idx + 1) % STILL_VAR_WINDOW;
    vt->count++;
}

static float VarTracker_Variance(VarTracker_t *vt)
{
    if (vt->count < 4) return 9999.0f;  /* 样本不足，返回大值 */
    float mean = vt->sum / vt->count;
    float var  = (vt->sum_sq / vt->count) - (mean * mean);
    return (var > 0.0f) ? var : 0.0f;   /* 防浮点舍入负值 */
}

static uint8_t VarTracker_IsStill(VarTracker_t *vt)
{
    return (vt->count >= STILL_VAR_WINDOW)
        && (VarTracker_Variance(vt) < STILL_VAR_THRESH);
}

/* ---- 指针弹道加速 ---- */
static float apply_ballistics(float omega)
{
    float abs_w = (omega > 0.0f) ? omega : -omega;
    if (abs_w <= BALLISTIC_THRESH)
        return omega;   /* 精密区：线性 1:1 */

    float sign   = (omega > 0.0f) ? 1.0f : -1.0f;
    float excess = abs_w - BALLISTIC_THRESH;
    /* EXP=1.5: powf(x,1.5) = x * sqrtf(x)，避免 powf() 开销 */
    float boosted = BALLISTIC_THRESH + BALLISTIC_SCALE * excess * sqrtf(excess);
    return sign * boosted;
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_USB_DEVICE_Init();
	HAL_Delay(100);
  MX_TIM2_Init();
  MX_I2C1_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
  MPU6050_Init();
  HAL_Delay(50);   /* 等待 MPU6050 上电稳定 */
  HAL_TIM_Base_Start_IT(&htim2);

  /* 加载出厂默认增益 (无需用户校准) */
  gain_z_pos = GAIN_Z_POS_DEFAULT;
  gain_z_neg = GAIN_Z_NEG_DEFAULT;
  gain_x_pos = GAIN_X_POS_DEFAULT;
  gain_x_neg = GAIN_X_NEG_DEFAULT;

  /* 初始化方差跟踪器 + 自动静止检测状态 */
  VarTracker_Init(&vt_x);
  VarTracker_Init(&vt_y);
  VarTracker_Init(&vt_z);
  sys_state     = SYS_INIT;
  init_substate = 0;
  init_timeout  = 0;

  mouseReport[0] = 0x00;
  mouseReport[1] = 0;
  mouseReport[2] = 0;
  mouseReport[3] = 0;

  printf("AirMouse V2: auto-init (keep sensor still)...\r\n");
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
      if (flag_mpu6050) {
          flag_mpu6050 = 0;
          MPU6050_GetData((int16_t*)&Acc_x, (int16_t*)&Acc_y, (int16_t*)&Acc_z,
                          (int16_t*)&Gyro_x, (int16_t*)&Gyro_y, (int16_t*)&Gyro_z);

          /* 去零偏，得到真实角速度 (°/s) */
          gyro_x_dps = Gyro_x / GYRO_SCALE - bias_x;
          gyro_y_dps = Gyro_y / GYRO_SCALE - bias_y;
          gyro_z_dps = Gyro_z / GYRO_SCALE - bias_z;

          /* ================================================================ */
          /*  自动静止检测 — INIT 阶段                                        */
          /* ================================================================ */
          if (sys_state == SYS_INIT) {

              VarTracker_Push(&vt_x, gyro_x_dps);
              VarTracker_Push(&vt_y, gyro_y_dps);
              VarTracker_Push(&vt_z, gyro_z_dps);

              switch (init_substate) {

              case 0:   /* 等待传感器静止 */
                  if (VarTracker_IsStill(&vt_x) &&
                      VarTracker_IsStill(&vt_y) &&
                      VarTracker_IsStill(&vt_z)) {
                      init_substate = 1;
                      init_cnt      = 0;
                      init_sum_x = init_sum_y = init_sum_z = 0;
                      printf("  still detected, sampling bias...\r\n");
                  } else if (++init_timeout >= ZERO_TIMEOUT) {
                      /* 超时：用零偏=0，直接进入运行 */
                      bias_x = bias_y = bias_z = 0.0f;
                      sys_state = SYS_RUNNING;
                      printf("  timeout! bias=0, RUNNING\r\n");
                  }
                  break;

              case 1:   /* 采集零偏样本 */
                  init_sum_x += Gyro_x;
                  init_sum_y += Gyro_y;
                  init_sum_z += Gyro_z;

                  if (++init_cnt >= ZERO_SAMPLES) {
                      bias_x = (init_sum_x / (float)ZERO_SAMPLES) / GYRO_SCALE;
                      bias_y = (init_sum_y / (float)ZERO_SAMPLES) / GYRO_SCALE;
                      bias_z = (init_sum_z / (float)ZERO_SAMPLES) / GYRO_SCALE;
                      sys_state = SYS_RUNNING;
                      printf("  bias X=%.2f Y=%.2f Z=%.2f dps — RUNNING\r\n",
                             bias_x, bias_y, bias_z);
                  } else {
                      /* 采集期间检测是否用户动了传感器 */
                      float var_max = VarTracker_Variance(&vt_x);
                      if (VarTracker_Variance(&vt_y) > var_max) var_max = VarTracker_Variance(&vt_y);
                      if (VarTracker_Variance(&vt_z) > var_max) var_max = VarTracker_Variance(&vt_z);
                      if (var_max > STILL_VAR_THRESH * 3.0f) {
                          /* 传感器被移动，回到等待静止状态 */
                          init_substate = 0;
                          init_timeout  = ZERO_TIMEOUT / 2;  /* 加速重试 */
                          printf("  moved! retry...\r\n");
                      }
                  }
                  break;
              }
          }

          /* ================================================================ */
          /*  正常运行 — RUNNING                                               */
          /* ================================================================ */
          else {

              /* --- 0. 陀螺级死区：滤除微量零偏残余 --- */
              if (gyro_x_dps > -DEAD_ZONE_DPS && gyro_x_dps < DEAD_ZONE_DPS)
                  gyro_x_dps = 0.0f;
              if (gyro_z_dps > -DEAD_ZONE_DPS && gyro_z_dps < DEAD_ZONE_DPS)
                  gyro_z_dps = 0.0f;

              /* --- 1. 分向增益预缩放 --- */
              float omega_x = (gyro_x_dps > 0.0f)
                              ? gain_x_pos * gyro_x_dps
                              : gain_x_neg * gyro_x_dps;
              float omega_z = (gyro_z_dps > 0.0f)
                              ? gain_z_pos * gyro_z_dps
                              : gain_z_neg * gyro_z_dps;

              /* --- 2. 指针弹道加速 --- */
              float ball_x = apply_ballistics(omega_x);
              float ball_z = apply_ballistics(omega_z);

              /* --- 3. 方向映射 (Z→水平dx, X→垂直dy) --- */
              float raw_dx = -ball_z;
              float raw_dy = -ball_x;

              /* --- 4. 亚像素累加器 (分数保持，消除量化不对称) --- */
              accum_x += raw_dx;
              accum_y += raw_dy;
              int8_t dx = (int8_t)accum_x;
              int8_t dy = (int8_t)accum_y;
              accum_x -= dx;
              accum_y -= dy;

              /* --- 5. 死区 + HID 发送 --- */
              if (dx != 0 || dy != 0) {
                  mouseReport[1] = dx;
                  mouseReport[2] = dy;
                  USBD_HID_SendReport(&hUsbDeviceFS, (uint8_t*)mouseReport,
                                      sizeof(mouseReport));

                  /* 积分抗漂：仅在有发送时累计 */
                  net_disp_x += dx;
                  net_disp_y += dy;
              }

              /* --- 6. 在线偏置 EMA 跟踪 (静止时微调 bias) --- */
              {
                  static uint8_t  ema_still_cnt = 0;
                  static uint32_t ema_sum_x = 0, ema_sum_z = 0;
                  static uint8_t  ema_collecting = 0;

                  /* 简化的静止检测：用角速度的绝对值判断 */
                  float ax = (gyro_x_dps > 0.0f) ? gyro_x_dps : -gyro_x_dps;
                  float az = (gyro_z_dps > 0.0f) ? gyro_z_dps : -gyro_z_dps;

                  if (ax < BIAS_STILL_VAR && az < BIAS_STILL_VAR) {
                      if (!ema_collecting) {
                          ema_collecting = 1;
                          ema_sum_x = 0;
                          ema_sum_z = 0;
                          ema_still_cnt = 0;
                      }
                      ema_sum_x += Gyro_x;
                      ema_sum_z += Gyro_z;
                      ema_still_cnt++;

                      if (ema_still_cnt >= BIAS_STILL_WINDOW) {
                          float inst_x = (ema_sum_x / (float)BIAS_STILL_WINDOW) / GYRO_SCALE;
                          float inst_z = (ema_sum_z / (float)BIAS_STILL_WINDOW) / GYRO_SCALE;
                          bias_x = BIAS_EMA_ALPHA * bias_x + (1.0f - BIAS_EMA_ALPHA) * inst_x;
                          bias_z = BIAS_EMA_ALPHA * bias_z + (1.0f - BIAS_EMA_ALPHA) * inst_z;
                          ema_collecting = 0;
                      }
                  } else {
                      ema_collecting = 0;
                  }
              }

              /* --- 7. 积分抗漂 (5秒结算) --- */
              if (++drift_timer >= ANTI_DRIFT_WINDOW) {
                  drift_timer = 0;

                  float ndx = (net_disp_x > 0.0f) ? net_disp_x : -net_disp_x;
                  float ndy = (net_disp_y > 0.0f) ? net_disp_y : -net_disp_y;

                  if (ndx > ANTI_DRIFT_THRESH) {
                      bias_z -= net_disp_x * ANTI_DRIFT_K;
                  }
                  if (ndy > ANTI_DRIFT_THRESH) {
                      bias_x -= net_disp_y * ANTI_DRIFT_K;
                  }

                  net_disp_x = 0.0f;
                  net_disp_y = 0.0f;
              }
          }
      }
      //HAL_Delay(10);
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USB;
  PeriphClkInit.UsbClockSelection = RCC_USBCLKSOURCE_PLL_DIV1_5;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    static uint8_t i = 0;
    i++;
    if (i == 10) {
        i = 0;
        flag_mpu6050 = 1;
    }
}

int fputc(int ch, FILE *f)
{
    HAL_UART_Transmit(&huart1, (uint8_t *)&ch, 1, 1000);
    return ch;
}

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
