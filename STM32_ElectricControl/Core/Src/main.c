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
#include "can.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#if defined(ZDT42_MOTOR_TARGET)
#include "zdt42_can.h"
#include "chassis.h"
#endif
#if defined(ZDT42_VISION_TARGET)
#include "line_follow.h"
#include "usart.h"
#endif
#if defined(ROBOT_CAN_TARGET) || defined(ZDT42_VISION_TARGET)
#include "robot_can.h"
#if defined(ZDT42_VISION_TARGET)
#include "block_vision.h"
#include "mission.h"
#endif
#include "debug_uart.h"
#include "hiwonder_servo.h"
#include "sg90_gripper.h"
#include "usart.h"
#endif
#include "key.h"
#include "can_bench.h"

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
/* What the chassis does on boot:
     0 = idle, apply Chassis_SetVelocity() yourself
     1 = repeat the forward / backward / left / right sequence until KEY0
     2 = wheel mapping test, one wheel at a time: FL, RL, FR, RR
   Mapping confirmed 2026-11-26 (order 2,1,3,4; first turned = front left).
   On 1: the car runs the sequence by itself after power-up, which is what KEY0
   needs in order to have something to switch off. */
#define CHASSIS_BOOT_MODE 1

/* 圆环任务模式：在 b474c46 主循环结构上加"巡线到直道才触发接近"。
   主循环五阶段（严格沿用 b474c46 的握手/门控节奏）：
     phase0 上电静止 5s 等 K230 开机，每 500ms 发 $RUN 唤醒巡线板
     phase1 360 巡线数弯（flags.bit2 直道判据），过 MIDDLE_TRIGGER_CURVES 个弯回直道→进入接近
     phase2 接近：停巡线 + 开右侧物块摄像头，等物块板 >=3 帧 $P 才放行 120mm/s 直行；
            圆环进中心带(state=2) 停车 → 切物块闭环自动对准(dx底盘 dy龙门架)
     phase3 对准停稳后保持 5s
     phase4 恢复 360 巡线走完剩余赛道 */
#define MIDDLE_BLOCK_BOOT_APPROACH 1

#if MIDDLE_BLOCK_BOOT_APPROACH
#define MIDDLE_BOOT_WAIT_MS         5000U   /* 上电静止等 K230 开机 */
#define MIDDLE_RUN_RETRY_MS          500U   /* 每 500ms 发 $RUN 唤醒巡线板 */
#define MIDDLE_BLOCK_MIN_FRAMES        3U   /* 物块板有效 $P 帧 = 摄像头已跑起来 */
#define MIDDLE_TRIGGER_CURVES          2U   /* 过几个弯后触发圆环任务 */
#define MIDDLE_STRAIGHT_CONFIRM_MS   500U   /* 直道稳定多久算"回到直道" */
#define MIDDLE_AFTER_ALIGN_MS       5000U   /* 对准停稳后保持 5s 再恢复巡线 */
#define MIDDLE_LINE_SPEED           360.0f  /* 巡线速度 */

static uint8_t  middle_phase;             /* 0上电等K230 1巡线数弯 2接近 3对准停5s 4恢复巡线 */
static uint32_t middle_last_run_ms;       /* 上次发 $RUN 时刻 */
static bool     middle_block_ready;       /* 物块板已收到 >=3 帧 $P */
static bool     middle_approach_inited;   /* 接近阶段初始化(Pause/开摄像头)是否已做一次 */
static bool     middle_started;           /* 已放行 120 直行 */
static uint8_t  middle_curve_count;       /* 已完成弯道数 */
static bool     middle_in_curve;          /* 当前在弯道 */
static uint32_t middle_straight_since_ms; /* 进入直道时刻，0=不在直道 */
static uint32_t middle_align_done_ms;     /* 对准停稳时刻，0=未完成 */
static const ChassisVelocity middle_velocity = {120.0f, 0.0f, 0.0f};
#endif

#if defined(ZDT42_VISION_TARGET)
/* 0x23 联调遥测 payload+156：bit0 物块就绪 bit1 已起步 bit2 巡线有帧，
   bit3~4 中间块阶段(0接近/1对准中/2已停稳)，
   byte1 巡线帧数低8位，byte2 物块帧数低8位，byte3 RUN 发送数低8位。 */
volatile uint32_t middle_watch_debug;
#endif

#if defined(CAN_BENCH_HSI16)
static void CAN_Bench_ConfigureHsi16(void)
{
  RCC_OscInitTypeDef oscillator = {0};
  RCC_ClkInitTypeDef clocks = {0};

  oscillator.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  oscillator.HSIState = RCC_HSI_ON;
  oscillator.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  oscillator.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&oscillator) != HAL_OK)
  {
    Error_Handler();
  }

  clocks.ClockType = RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK |
                     RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  clocks.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  clocks.AHBCLKDivider = RCC_SYSCLK_DIV1;
  clocks.APB1CLKDivider = RCC_HCLK_DIV1;
  clocks.APB2CLKDivider = RCC_HCLK_DIV1;
  if (HAL_RCC_ClockConfig(&clocks, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}
#endif

static void AppHandleKeys(void)
{
#if defined(ZDT42_MOTOR_TARGET) && ZDT42_QUERY_TX_ONLY == 0
  if (Key_WasPressed(KEY_ID_KEY0))
  {
#if defined(ROBOT_CAN_TARGET) || defined(ZDT42_VISION_TARGET)
    RobotCan_LatchDisable();
#else
    Chassis_LatchDisable();
#endif
    /* 不再发 $STOP：K230 收到 $STOP 会 running=False、停止采图，
       表现就是画面冻结在最后一帧、steer 值不变。急停只锁电机。 */
  }
#endif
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
#if defined(CAN_BENCH_HSI16)
  CAN_Bench_ConfigureHsi16();
#else

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */
#endif

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_CAN1_Init();
  MX_CAN2_Init();
  /* USER CODE BEGIN 2 */
  Key_Init();
#if defined(ZDT42_MOTOR_TARGET) && ZDT42_QUERY_TX_ONLY != ZDT42_QUERY_COMPARE
  Zdt42_Start(&hcan1);
  Chassis_Init();
#if defined(ROBOT_CAN_TARGET) || defined(ZDT42_VISION_TARGET)
  RobotCan_Init();
  MX_USART1_UART_Init();
  DebugUart_Init(&huart1);
  MX_UART5_Init();
  /* Leave the old PC10/PC11 route passive while its board-level fault is investigated. */
  HAL_NVIC_DisableIRQ(UART4_IRQn);
  __HAL_RCC_UART4_CLK_DISABLE();
  HAL_GPIO_DeInit(GPIOC, GPIO_PIN_10 | GPIO_PIN_11);
  /* ID8 bus gripper retired; USART6 remains unused. */
  HiwonderServo_Init(&huart5, NULL);
  Gripper_Init();
#endif
#if defined(ZDT42_VISION_TARGET)
  MX_USART3_UART_Init();   /* 巡线 K230 视觉板 PB10/PB11；USART1 保留给 debug */
  LineFollow_Init(&huart3);
  MX_USART2_UART_Init();   /* 物块 K230 PA2/PA3 */
  BlockVision_Init(&huart2);
  Mission_Init();
#if MIDDLE_BLOCK_BOOT_APPROACH
  /* 上电不巡线、不动：phase0 静止 5s 等 K230 开机，主循环里再唤醒与巡线。 */
  robot_can.vision_enabled = 0U;
#else
  LineFollow_Start();   /* 上电自动巡线；任务启动/色环接管由 Mission 暂停并接管 */
#endif
#elif defined(ROBOT_CAN_TARGET)
  /* Commands arrive from the dedicated debug UART or EmberProbe. */
#elif CHASSIS_BOOT_MODE == 2
  Chassis_StartWheelTest();
#elif CHASSIS_BOOT_MODE == 1
  Chassis_StartSelfTest();
#endif
#else
  CAN_Bench_Start();
#endif
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    /* Handle KEY0 before the driver can dispatch any queued motion. */
    Key_Update();
    AppHandleKeys();

#if defined(ZDT42_MOTOR_TARGET) && ZDT42_QUERY_TX_ONLY == ZDT42_QUERY_COMPARE
    CAN_Bench_PollQueryComparison();
#elif defined(ZDT42_MOTOR_TARGET)
#if defined(ZDT42_VISION_TARGET)
#if MIDDLE_BLOCK_BOOT_APPROACH
    uint32_t now = HAL_GetTick();
    const uint8_t MIDDLE_STRAIGHT_FLAG = 0x04U;

    switch (middle_phase)
    {
    case 0: /* 上电静止 5s 等 K230 开机，每 500ms 发 $RUN 唤醒巡线板 */
        Chassis_Stop();
        if (now - middle_last_run_ms >= MIDDLE_RUN_RETRY_MS)
        {
            middle_last_run_ms = now;
            LineFollow_SendRun();
        }
        if (now >= MIDDLE_BOOT_WAIT_MS)
        {
            LineFollow_Start();        /* armed=true，开始 360 巡线 */
            robot_can.vision_enabled = 1U;
            middle_phase = 1U;
        }
        break;

    case 1: /* 360 巡线：用 flags.bit2 数弯道完成，够数且回直道→进入接近 */
        if (robot_can.vision_enabled)
        {
            LineFollow_Update();
        }
        if (line_follow.received_frames > 0U)
        {
            bool straight = ((line_follow.flags & MIDDLE_STRAIGHT_FLAG) != 0U);
            if (!straight)
            {
                middle_in_curve = true;
                middle_straight_since_ms = 0U;
            }
            else if (middle_in_curve)
            {
                if (middle_straight_since_ms == 0U)
                {
                    middle_straight_since_ms = now;
                }
                else if ((now - middle_straight_since_ms) >= MIDDLE_STRAIGHT_CONFIRM_MS)
                {
                    middle_in_curve = false;
                    middle_straight_since_ms = 0U;
                    if (middle_curve_count < 255U)
                    {
                        ++middle_curve_count;
                    }
                    if (middle_curve_count >= MIDDLE_TRIGGER_CURVES)
                    {
                        middle_phase = 2U;   /* 进入接近阶段 */
                    }
                }
            }
        }
        break;

    case 2: /* 接近：停巡线 + 开右侧物块摄像头；等物块板 $P 帧起来才放行 120 直行 */
        /* ★初始化只做一次：Pause/EnableMiddleWatch 每帧重调会把物块视觉状态
           (phase_seen/processed/aligned_count) 反复清零，导致永远到不了 state=2。 */
        if (!middle_approach_inited)
        {
            LineFollow_Pause();                  /* 停巡线接管底盘(只一次) */
            BlockVision_EnableMiddleWatch(1U);   /* 开物块摄像头盯圆环(只一次) */
            middle_approach_inited = true;
        }
        /* 保持发 $RUN 让巡线板别停(恢复时可直接接管) */
        if (now - middle_last_run_ms >= MIDDLE_RUN_RETRY_MS)
        {
            middle_last_run_ms = now;
            LineFollow_SendRun();
        }
        if (block_vision.frames >= MIDDLE_BLOCK_MIN_FRAMES)
        {
            middle_block_ready = true;
        }
        /* 物块摄像头起来了才放行 120 直行(只设一次，避免覆盖后续对准停车) */
        if (!middle_started && middle_block_ready)
        {
            (void)Chassis_SetVelocity(&middle_velocity);
            middle_started = true;
        }
        /* 圆环进中心带(state=2)：BlockVision 内部已停车并切闭环对准 */
        if (middle_started && BlockVision_MiddleStage() == 2U && middle_align_done_ms == 0U)
        {
            middle_align_done_ms = now;
            Chassis_Stop();
        }
        if (middle_align_done_ms != 0U)
        {
            middle_phase = 3U;   /* 已停稳，进入 5s 保持 */
        }
        break;

    case 3: /* 对准停稳后保持 5s */
        Chassis_Stop();
        if ((now - middle_align_done_ms) >= MIDDLE_AFTER_ALIGN_MS)
        {
            BlockVision_SetEnabled(false);
            LineFollow_SetSpeed(MIDDLE_LINE_SPEED);
            LineFollow_Start();
            robot_can.vision_enabled = 1U;
            middle_phase = 4U;
        }
        break;

    default: /* 4：恢复 360 巡线，走完剩余赛道 */
        if (robot_can.vision_enabled)
        {
            LineFollow_Update();
        }
        break;
    }
    middle_watch_debug =
        (middle_block_ready ? 1U : 0U) |
        (middle_started ? 2U : 0U) |
        (line_follow.received_frames >= 3U ? 4U : 0U) |
        ((middle_phase & 3U) << 3) |
        ((line_follow.received_frames < 255U ? line_follow.received_frames : 255U) << 8) |
        ((block_vision.frames < 255U ? block_vision.frames : 255U) << 16) |
        ((middle_curve_count < 255U ? middle_curve_count : 255U) << 24);
#else
    /* 单独测巡线：上电 360mm/s 巡线。
       Mission 取放阶段会 PauseVision 让出底盘；手动接管时 vision_enabled=0。 */
    if (robot_can.vision_enabled)
    {
      LineFollow_Update();
    }
    /* 让上位机 0x23 显示"巡线中"，帧数/RUN 数照常上报。 */
    middle_watch_debug =
        4U |                                            /* bit2 巡线有帧 */
        (3U << 3) |                                     /* 阶段3=巡线中 */
        ((line_follow.received_frames < 255U ? line_follow.received_frames : 255U) << 8) |
        ((line_follow.run_tx_frames < 255U ? line_follow.run_tx_frames : 255U) << 24);
#endif
    BlockVision_Update();
    Mission_Update();
#endif
    /* Chassis_Update() pumps Zdt42_Poll() and dispatches one motor command
       per slot, so do not call Zdt42_Poll() here as well. */
    Chassis_Update();
#if defined(ROBOT_CAN_TARGET) || defined(ZDT42_VISION_TARGET)
    RobotCan_Poll();
    HiwonderServo_Poll();
    Gripper_Update();
    DebugUart_Poll();
#endif
#else
    CAN_Bench_Poll();
#endif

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

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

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
