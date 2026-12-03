/* USER CODE BEGIN Header */
/**
  **************************************************************************
  * @file           : main.c
  * @brief          : CVIR 电控二轮考核 —— 四自由度舵机机械臂主程序
  *                    状态机：BOOT → MANUAL/AUTO/HOMING → FAULT
  *                    通讯：严格实现任务书《附件一：通讯协议 V1.0》
  **************************************************************************
  * 说明：本文件基于 CubeMX 生成的 main.c，USER CODE 区之外请勿手改，
  *       重新生成工程时 USER CODE 区内容会保留。
  **************************************************************************
  */
/* USER CODE END Header */

#include "main.h"
#include "usb_device.h"

/* 私有包含 */
#include "app_config.h"
#include "servo.h"
#include "imu.h"
#include "usb_report.h"

#include <stdio.h>
#include <string.h>

/* Private function prototypes */
/* 机械臂适配：外设句柄全局定义（新版CubeMX原在main.c定义，替换业务main后补回）*/
TIM_HandleTypeDef  htim2;
I2C_HandleTypeDef  hi2c1;
UART_HandleTypeDef huart1;

void SystemClock_Config(void);
/* 机械臂适配：外设初始化函数前置声明（定义在文件末尾）*/
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM2_Init(void);
static void MX_USART1_UART_Init(void);

/* ---------- printf 重定向到 USART1（GCC / newlib）---------- */
#if DBG_PRINT_ENABLE
int _write(int fd, char *ptr, int len)
{
  (void)fd;
  HAL_UART_Transmit(&DBG_UART_HANDLE, (uint8_t*)ptr, (uint16_t)len, 100);
  return len;
}
#endif

/* ---------- 全局状态 ---------- */
static SysState_t   s_state = SYS_BOOT;
static uint8_t      s_errCode = FAULT_NONE;
static ReportSnapshot_t s_snap;

/* 节拍时间戳 */
static uint32_t s_lastImu = 0;
static uint32_t s_lastInterp = 0;
static uint32_t s_lastKey = 0;
static uint32_t s_lastAuto = 0;

/* 按键消抖 */
static uint8_t s_keyPrev = 0;
static uint32_t s_keyDebounce = 0;

/* 自动演示动作序列（角度） */
static const float AUTO_POSE_A[SERVO_COUNT] = { 30.0f, 60.0f, 120.0f, 90.0f };
static const float AUTO_POSE_B[SERVO_COUNT] = { 150.0f, 120.0f, 40.0f, 30.0f };
static uint8_t s_autoToggle = 0;

/* 指令超时保持姿态：只在"状态由未超时→超时"的边沿停一次，避免反复调用 */
static uint8_t s_tmoHold = 0;

/* ---------- 状态切换 ---------- */
static void setState(SysState_t st)
{
  if (s_state == st) return;
  s_state = st;
  printf("[STATE] -> %d\r\n", (int)st);
}

/* ---------- 进入故障安全态（统一入口）---------- */
static void enterFault(uint8_t code)
{
  Servo_Stop();
  s_errCode = code;
  setState(SYS_FAULT);
  LED_ON();                    /* 故障灯常亮 */
}

/* ---------- 上电自检：LED 闪 3 次 + 串口打印 ---------- */
static void selfTest(void)
{
  printf("\r\n===== CVIR Round2 Self-Test =====\r\n");
  printf("[BOOT] Project=robotarm (ec-round2)\r\n");   /* T0：工程名（小写，与工程名 s / 仓库名 ec-round2 一致） */
  printf("[BOOT] MCU=STM32F103C8T6, CLK=72MHz\r\n");

  /* T0：上电打印复位原因，便于核查复位源（引脚/软件/看门狗/掉电） */
  printf("[BOOT] Reset cause:");
  if (__HAL_RCC_GET_FLAG(RCC_FLAG_LPWRRST)) printf(" LOWPOWER");
  if (__HAL_RCC_GET_FLAG(RCC_FLAG_WWDGRST)) printf(" WWDG");
  if (__HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST)) printf(" IWDG");
  if (__HAL_RCC_GET_FLAG(RCC_FLAG_SFTRST))  printf(" SOFTWARE");
  if (__HAL_RCC_GET_FLAG(RCC_FLAG_PORRST))  printf(" POR/PDR");
  if (__HAL_RCC_GET_FLAG(RCC_FLAG_PINRST))  printf(" PIN");
  printf("\r\n");
  __HAL_RCC_CLEAR_RESET_FLAGS();

  /* LED 闪 3 次，表示自检开始 */
  for (uint8_t i = 0; i < 3; ++i) {
    LED_ON();  HAL_Delay(150);
    LED_OFF(); HAL_Delay(150);
  }
  printf("[BOOT] LED blink OK\r\n");

  /* 按键自检：读一次当前电平 */
  printf("[BOOT] KEY level=%d (1=released)\r\n", KEY_PRESSED() ? 0 : 1);

  /* MPU6050 自检 */
  uint8_t imuRet = IMU_Init();
  if (imuRet == IMU_OK) {
    printf("[BOOT] MPU6050 OK (WHO_AM_I=0x68)\r\n");
  } else {
    printf("[BOOT] MPU6050 FAIL (ret=%d) -> FAULT\r\n", imuRet);
    enterFault(FAULT_IMU_TIMEOUT);
  }

  /* 舵机自检：回中 */
  Servo_Init();
  printf("[BOOT] Servo PWM 50Hz x4, homed\r\n");
  HAL_Delay(500);

  USB_Report_Init();
  printf("[BOOT] USB CDC ready, VID/PID=0483:5740\r\n");

  printf("[BOOT] Self-test done. Enter MANUAL.\r\n");
  if (s_state != SYS_FAULT) {
    s_errCode = FAULT_NONE;
    setState(SYS_MANUAL);
  }
  LED_OFF();
}

/* ---------- 组装 status 位（任务书 4.1 节位定义）---------- */
static uint8_t buildStatus(void)
{
  uint8_t st = 0U;
  if (s_state == SYS_AUTO)         st |= ST_AUTO;      /* bit0 手动/自动 */
  if (s_state == SYS_HOMING)       st |= ST_HOMING;    /* bit1 回零 */
  if (s_state == SYS_FAULT)        st |= ST_FAULT;     /* bit2 故障 */
  if (Servo_IsMoving())            st |= ST_MOVING;    /* bit3 运动 */
  if (!IMU_IsHealthy())            st |= ST_I2C_FAIL;  /* bit4 I2C 失效 */
  if (USB_Report_IsCmdTimeout())   st |= ST_CMD_TIMEOUT;/* bit5 指令超时 */
  /* bit6~bit7 保留填 0（附件一 4.1）：T3 越界钳位「状态位」不占协议保留位，
     而是落在设备内部状态字 Servo_GetLimitFlags()（bit0~3=四轴，本次指令是否钳位）。
     钳位结果对上位机可见：q_tgt 回报钳位后的目标角（下发 200°→回报限位值）；
     调试可用 Servo_GetLimitFlags() 取证，但绝不写入 0x10 帧的 status。 */
  return st;
}

/* ---------- 处理一条下行命令（附件一 §4.2~4.6）---------- */
static void handleCommand(const UsbCommand_t *cmd)
{
  switch (cmd->type) {
    case CMD_TARGET:
      /* 0x20 目标角度：故障态拒绝执行（任务书 §6 安全优先）*/
      if (s_state == SYS_FAULT) {
        printf("[CMD] target ignored in FAULT\r\n");
        break;
      }
      if (cmd->profile == 0U) {
        /* profile=0 阶跃：直接到位（用于紧急定位，仍过软限位）*/
        Servo_SetAll((float*)cmd->target);
      } else {
        /* profile=1 梯形 / 2 S曲线：本工程用梯形插补（同起同停、速度连续）*/
        uint32_t dur = (cmd->duration_ms == 0U) ? MOVE_TIME_MIN_MS : cmd->duration_ms;
        Servo_StartMove(cmd->target, dur);
      }
      break;

    case CMD_MODE:
      /* 0x21 模式切换：0手动 1自动 2回零 3清除故障 */
      switch (cmd->value) {
        case 0U:  /* 手动 */
          if (s_state == SYS_FAULT) break;            /* 故障只能靠 3 复位 */
          Servo_Stop(); setState(SYS_MANUAL);
          break;
        case 1U:  /* 自动 */
          if (s_state == SYS_FAULT) break;
          s_autoToggle = 0; setState(SYS_AUTO);
          break;
        case 2U:  /* 回零 */
          if (s_state == SYS_FAULT) break;
          Servo_GoHome(); setState(SYS_HOMING);
          break;
        case 3U:  /* 清除故障：任务书 §6 规定急停后仅 0x21=3 可复位 */
          if (s_state == SYS_FAULT) {
            if (IMU_Init() == IMU_OK) {
              s_errCode = FAULT_NONE;
              setState(SYS_MANUAL);
              LED_OFF();
              printf("[CMD] fault cleared by host\r\n");
            } else {
              printf("[CMD] fault clear failed (IMU still down)\r\n");
            }
          }
          break;
        default: break;
      }
      break;

    case CMD_ESTOP:
      /* 0x22 急停：1=立即停止输出并进入故障态；0 保留 */
      if (cmd->value == 1U) {
        enterFault(FAULT_ESTOP);
        printf("[CMD] ESTOP -> FAULT (clear with 0x21=3)\r\n");
      }
      break;

    case CMD_HEARTBEAT:  /* 0x23 原样回发已在协议层完成，主循环无需动作 */
    case CMD_VERSION:    /* 0x24 版本应答已在协议层完成 */
    default:
      break;
  }
}

/* ---------- 按键扫描（短按切模式，本地兜底）---------- */
static void keyScan(void)
{
  uint32_t now = HAL_GetTick();
  if ((uint32_t)(now - s_lastKey) < 20U) return;   /* 20ms 扫描 */
  s_lastKey = now;

  uint8_t pressed = KEY_PRESSED();
  if (pressed && !s_keyPrev) {
    s_keyDebounce = now;
  }
  if (!pressed && s_keyPrev) {
    /* 释放：若按住时间 < 800ms 视为短按 */
    if ((uint32_t)(now - s_keyDebounce) < 800U) {
      if (s_state == SYS_MANUAL) {
        setState(SYS_AUTO);
        s_autoToggle = 0;
      } else if (s_state == SYS_AUTO) {
        Servo_Stop();
        setState(SYS_HOMING);
      } else if (s_state == SYS_HOMING) {
        setState(SYS_MANUAL);
      } else if (s_state == SYS_FAULT) {
        /* 故障态本地恢复：重新初始化 IMU（与上位机 0x21=3 等效）*/
        if (IMU_Init() == IMU_OK) {
          s_errCode = FAULT_NONE;
          setState(SYS_MANUAL);
          LED_OFF();
          printf("[STATE] fault cleared by key\r\n");
        }
      }
    }
  }
  s_keyPrev = pressed;
}

/* ---------- 主程序 ---------- */
int main(void)
{
  HAL_Init();
  SystemClock_Config();

  MX_GPIO_Init();
  MX_TIM2_Init();       /* 四路 50Hz PWM */
  MX_I2C1_Init();       /* MPU6050 */
  MX_USART1_UART_Init();/* 调试串口 */
  MX_USB_DEVICE_Init(); /* USB CDC */

  selfTest();

  while (1)
  {
    uint32_t now = HAL_GetTick();
    UsbCommand_t cmd;

    /* 1) USB 连接探测 + 下行命令处理 */
    USB_Report_Probe();
    while (USB_Report_PollCommand(&cmd)) {
      handleCommand(&cmd);
    }

    /* 2) 指令超时保护：3 秒无 0x20/心跳 → 保持当前姿态（边沿停一次）*/
    if (USB_Report_IsConnected() && USB_Report_IsCmdTimeout()) {
      if (!s_tmoHold) {
        s_tmoHold = 1U;
        Servo_Stop();
        printf("[WARN] cmd timeout -> hold pose, set status bit5\r\n");
      }
    } else {
      s_tmoHold = 0U;
    }

    /* 3) 按键扫描 */
    keyScan();

    /* 4) IMU 采样 + 故障检测（1 秒超时进安全态）*/
    if ((uint32_t)(now - s_lastImu) >= IMU_SAMPLE_MS) {
      s_lastImu = now;
      IMU_Tick();
      if (!IMU_IsHealthy() && s_state != SYS_FAULT) {
        printf("[FAULT] IMU timeout! stop motion\r\n");
        enterFault(FAULT_IMU_TIMEOUT);
      }
    }

    /* 5) 插补节拍 */
    if ((uint32_t)(now - s_lastInterp) >= INTERP_PERIOD_MS) {
      s_lastInterp = now;
      Servo_Tick();
    }

    /* 6) 状态机自动演示动作 */
    if (s_state == SYS_AUTO && !Servo_IsMoving()) {
      if ((uint32_t)(now - s_lastAuto) >= 500U) {
        s_lastAuto = now;
        const float *pose = s_autoToggle ? AUTO_POSE_A : AUTO_POSE_B;
        Servo_StartMove(pose, MOVE_TIME_DEFAULT_MS);
        s_autoToggle ^= 1;
      }
    } else if (s_state == SYS_HOMING && !Servo_IsMoving()) {
      Servo_GoHome();
      setState(SYS_MANUAL);
    }

    /* 7) 更新上报快照 + USB 上报（角度 0.1° int16，小端由协议层处理）*/
    for (uint8_t i = 0; i < SERVO_COUNT; ++i) {
      s_snap.q_act[i] = (int16_t)(Servo_GetAngle(i)  * 10.0f);
      s_snap.q_tgt[i] = (int16_t)(Servo_GetTarget(i) * 10.0f);
    }
    s_snap.pitch  = (int16_t)(IMU_GetPitch() * 10.0f);
    s_snap.status = buildStatus();
    USB_Report_Tick(&s_snap);

    /* 8) 运行状态指示灯：正常慢闪 */
    if (s_state != SYS_FAULT) {
      static uint32_t ledTick = 0;
      if ((uint32_t)(now - ledTick) >= 500U) { ledTick = now; LED_TOGGLE(); }
    }
  }
}

/* ==========================================================================
 *  System Clock Configuration —— 72MHz，USB 48MHz（F103：PLL 9 倍频 → 72M，
 *  USB 分频 1.5 → 48M）。CubeMX 生成，勿手改。
 * ========================================================================== */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) Error_Handler();

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                              | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK) Error_Handler();

  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USB;
  PeriphClkInit.UsbClockSelection = RCC_USBCLKSOURCE_PLL_DIV1_5;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK) Error_Handler();
}

/* USER CODE BEGIN 4 */
/* USER CODE END 4 */

void Error_Handler(void)
{
  __disable_irq();
  while (1) { LED_ON(); HAL_Delay(100); LED_OFF(); HAL_Delay(100); }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line) { (void)file; (void)line; }
#endif


/* ===== 以下为 CubeMX 外设初始化函数（从新版工程提取，机械臂适配） ===== */

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /* USER CODE BEGIN MX_GPIO_Init_2 */
  /* 机械臂适配：LED(PC13) 输出 + KEY(PB0) 输入上拉 */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);
  GPIO_InitStruct.Pin = GPIO_PIN_0;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET); /* LED 灭 */
  /* USER CODE END MX_GPIO_Init_2 */
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 400000;  /* 快速模式 400kHz，任务书要求 */
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 71;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 19999;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
  HAL_TIM_MspPostInit(&htim2);

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}
