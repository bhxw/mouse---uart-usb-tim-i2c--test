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

/* ===== 空中鼠标：分向灵敏度校准 ===== */

/* 校准状态机 */
typedef enum {
    CALIB_ZERO  = 0,   /* 阶段0: 静止零偏采集 */
    CALIB_RANGE,       /* 阶段1: 全方位摆动，记录各方向最大角速度 */
    RUNNING            /* 阶段2: 正常运行，使用分向增益 */
} CalibState_t;

/* ---- 外设句柄 & 传感器原始数据 ---- */
uint8_t       mouseReport[4] = {0};
extern USBD_HandleTypeDef hUsbDeviceFS;
int16_t       Acc_x  = 0, Acc_y  = 0, Acc_z  = 0;
int16_t       Gyro_x = 0, Gyro_y = 0, Gyro_z = 0;
uint8_t       flag_mpu6050 = 0;

/* ---- 校准变量 ---- */
CalibState_t  calib_state  = CALIB_ZERO;
uint16_t      calib_cnt    = 0;
float         bias_x = 0.0f, bias_y = 0.0f, bias_z = 0.0f;  /* 零偏 (°/s) */

/* 各方向最大角速度 (°/s)，初始 1.0 防除零 */
float         max_z_pos = 1.0f, max_z_neg = 1.0f;   /* Z轴: 右(+)/左(-) */
float         max_x_pos = 1.0f, max_x_neg = 1.0f;   /* X轴: 上(+)/下(-) */

/* 分方向增益: 使每个方向的"最大舒适摆幅"映射到相同的目标光标速度 */
float         gain_z_pos = 0.75f, gain_z_neg = 0.75f;  /* 右/左 */
float         gain_x_pos = 0.25f, gain_x_neg = 0.25f;  /* 上/下 */

/* ---- 实时角速度 (°/s)，去零偏后 ---- */
float         gyro_x_dps = 0.0f, gyro_y_dps = 0.0f, gyro_z_dps = 0.0f;

/* ---- 可调参数 ---- */
#define CALIB_ZERO_SAMPLES   50      /* 零偏校准采样数 */
#define CALIB_RANGE_SAMPLES  300     /* 量程校准采样数 (~3秒 @100Hz) */
#define TARGET_SPEED         25.0f   /* 目标光标速度：最大摆幅时映射到此值 */
#define DEAD_ZONE_DPS        3.0f    /* 角速度死区 (°/s)，低于此值视为静止 */

/* MPU6050 陀螺灵敏度常数: ±500°/s 量程 = 65.6 LSB/(°/s) */
#define GYRO_SCALE           65.6f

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

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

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

  /* ===== 阶段0: 零偏校准 — 手指保持静止 ===== */
  printf("AirMouse: Phase0 - keep finger still...\r\n");
  {
      int32_t sum_x = 0, sum_y = 0, sum_z = 0;
      for (uint8_t i = 0; i < CALIB_ZERO_SAMPLES; i++) {
          MPU6050_GetData((int16_t*)&Acc_x, (int16_t*)&Acc_y, (int16_t*)&Acc_z,
                          (int16_t*)&Gyro_x, (int16_t*)&Gyro_y, (int16_t*)&Gyro_z);
          sum_x += Gyro_x;   /* 累加原始ADC值，避免循环内除法精度损失 */
          sum_y += Gyro_y;
          sum_z += Gyro_z;
      }
      bias_x = (sum_x / (float)CALIB_ZERO_SAMPLES) / GYRO_SCALE;
      bias_y = (sum_y / (float)CALIB_ZERO_SAMPLES) / GYRO_SCALE;
      bias_z = (sum_z / (float)CALIB_ZERO_SAMPLES) / GYRO_SCALE;
      printf("AirMouse: bias X=%.2f Y=%.2f Z=%.2f dps\r\n", bias_x, bias_y, bias_z);
  }

  /* ===== 阶段1: 量程校准 — 手指做全方位摆动 ===== */
  printf("AirMouse: Phase1 - move finger in ALL directions!\r\n");
  calib_state = CALIB_RANGE;
  calib_cnt   = 0;

  mouseReport[0] = 0x00;
  mouseReport[1] = 0;
  mouseReport[2] = 0;
  mouseReport[3] = 0;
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

          switch (calib_state) {

          /* ---- 阶段1: 量程采集 ---- */
          case CALIB_RANGE:
              /* 更新各方向最大角速度 (取绝对值) */
              if (gyro_z_dps > max_z_pos) max_z_pos = gyro_z_dps;
              if (gyro_z_dps < -max_z_neg) max_z_neg = -gyro_z_dps;
              if (gyro_x_dps > max_x_pos) max_x_pos = gyro_x_dps;
              if (gyro_x_dps < -max_x_neg) max_x_neg = -gyro_x_dps;

              if (++calib_cnt >= CALIB_RANGE_SAMPLES) {
                  /* 计算分向增益: gain = TARGET / max，将各方向最大值归一化到相同光标速度 */
                  gain_z_pos = TARGET_SPEED / max_z_pos;
                  gain_z_neg = TARGET_SPEED / max_z_neg;
                  gain_x_pos = TARGET_SPEED / max_x_pos;
                  gain_x_neg = TARGET_SPEED / max_x_neg;
                  calib_state = RUNNING;
                  printf("AirMouse: Phase2 - RUNNING!\r\n");
                  printf("  max: Z+=%.0f Z-=%.0f X+=%.0f X-=%.0f dps\r\n",
                         max_z_pos, max_z_neg, max_x_pos, max_x_neg);
                  printf("  gain: Z+=%.3f Z-=%.3f X+=%.3f X-=%.3f\r\n",
                         gain_z_pos, gain_z_neg, gain_x_pos, gain_x_neg);
              }
              break;

          /* ---- 阶段2: 正常运行 ---- */
          case RUNNING: {
              int8_t dx = 0, dy = 0;

              /* Z轴角速度 → 水平光标 (dx)：根据符号选用左/右增益 */
              if (gyro_z_dps > DEAD_ZONE_DPS)
                  dx = -(int8_t)(gain_z_pos * gyro_z_dps);
              else if (gyro_z_dps < -DEAD_ZONE_DPS)
                  dx = -(int8_t)(gain_z_neg * gyro_z_dps);

              /* X轴角速度 → 垂直光标 (dy)：根据符号选用上/下增益 */
              if (gyro_x_dps > DEAD_ZONE_DPS)
                  dy = -(int8_t)(gain_x_pos * gyro_x_dps);
              else if (gyro_x_dps < -DEAD_ZONE_DPS)
                  dy = -(int8_t)(gain_x_neg * gyro_x_dps);

              /* 仅在光标有位移时发送HID报告 */
              if (dx != 0 || dy != 0) {
                  mouseReport[1] = dx;
                  mouseReport[2] = dy;
                  USBD_HID_SendReport(&hUsbDeviceFS, (uint8_t*)mouseReport, sizeof(mouseReport));
              }
              break;
          }

          default:
              break;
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
