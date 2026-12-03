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

/* 上电第二块（中间块）接近模式：
   1 = 不跑巡线，底盘低速(120mm/s)直行，物块 K230 只盯第二块，对准后 F407 停车
   0 = 原行为：上电 360mm/s 纯巡线，物块视觉只在任务/action14 时启用 */
#define MIDDLE_BLOCK_BOOT_APPROACH 1

#if MIDDLE_BLOCK_BOOT_APPROACH
/* 上电先静止 5 秒等 K230 开机；放行条件 = 物块板收到有效 $P。
   巡线 K230 是被动设备，5 秒后由 F407 主动发 $RUN 唤醒并保持运行，
   但它的 STEER 帧不作为放行条件（主循环 armed=false，不接管底盘）。 */
#define MIDDLE_BOOT_WAIT_MS      5000U
#define MIDDLE_RUN_RETRY_MS       500U
#define MIDDLE_BLOCK_MIN_FRAMES   3U   /* 物块板有效 $P 帧 = 摄像头已跑起来 */
#define MIDDLE_AFTER_ALIGN_MS     5000U /* 对准停稳后保持 5 秒，再恢复巡线 */
static bool middle_started;
static bool middle_block_ready;
static uint32_t middle_last_run_ms;
static uint32_t middle_align_done_ms; /* 对准完成时刻，0=未完成；5秒后恢复巡线 */
static bool middle_line_resumed;      /* 已恢复巡线，进入正常巡线阶段 */
static bool middle_ring_watch;        /* 已切红环模式 */
static uint32_t middle_ring_align_ms; /* 红环对准停稳时刻，0=未完成 */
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
  /* 上电先不动：等 5 秒 + 两块 K230 握手成功，主循环才给 120mm/s 直行速度。 */
  BlockVision_EnableMiddleWatch(1U);   /* K230 AUTO_RUN 用 session=1 */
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
    /* 上电第二块接近 → 对准 → 恢复巡线 全流程：
       1) 先静止 5 秒等 K230 开机；
       2) 5 秒后每 500ms 发 $RUN 唤醒巡线 K230（被动设备），但不用它的帧当放行条件；
       3) 物块板收到有效 $P 就放行 120mm/s 直行；
       4) 第二块进中心带 → 停车 → 复用物块闭环自动对准；
       5) 对准停稳后保持 5 秒（供后续云台/夹爪操作预留），
          随后关物块视觉、恢复 360mm/s 正常巡线；
       6) 巡线中遇到十字 → OnCross() 停车。 */
    uint32_t now = HAL_GetTick();
    if (middle_line_resumed)
    {
        /* 物块已完成：切红环模式，360 全速巡线找红环；环进中心带停车对准。 */
        if (!middle_ring_watch)
        {
            BlockVision_EnableRingWatch(1U, 'R');   /* 切 find_rings 找红环(只一次) */
            middle_ring_watch = true;
        }
        if (middle_ring_align_ms == 0U)
        {
            /* 未对准前：360 全速巡线接近 */
            if (robot_can.vision_enabled)
            {
                LineFollow_Update();
            }
            /* 红环进中心带 + 对准停稳：停车并记录时刻 */
            if (BlockVision_MiddleStage() == 2U)
            {
                middle_ring_align_ms = now;
                Chassis_Stop();
            }
        }
        else
        {
            /* 圆环已对准停稳：冻结底盘(BlockVision 内部也锁)，保持。 */
            Chassis_Stop();
        }
    }
    else if (now >= MIDDLE_BOOT_WAIT_MS)
    {
        if (now - middle_last_run_ms >= MIDDLE_RUN_RETRY_MS)
        {
            middle_last_run_ms = now;
            LineFollow_SendRun();   /* 保持巡线板运行，恢复时可直接接管 */
        }
        /* armed=false：只解析/计数，不接管底盘。 */
        LineFollow_Update();
        if (block_vision.frames >= MIDDLE_BLOCK_MIN_FRAMES)
        {
            middle_block_ready = true;
        }
        if (!middle_started && middle_block_ready)
        {
            /* 物块摄像头起来了才放行：降速 120 并进入巡线(跟线不跑偏)。 */
            (void)LineFollow_SetSpeed(120.0f);
            LineFollow_Start();          /* armed=true，之后每帧 LineFollow_Update 以120巡线 */
            robot_can.vision_enabled = 1U;
            middle_started = true;
        }
        /* 对准停稳：记录时刻；BlockVision 内部已冻结底盘与龙门架。 */
        if (!middle_align_done_ms && BlockVision_MiddleStage() == 2U)
        {
            middle_align_done_ms = now;
            Chassis_Stop();
        }
        /* 停满 5 秒：恢复全速 360 巡线并切红环模式。
           ★必须调 EnableRingWatch：它内部 Configure 清除 middle_done
           （否则 BlockVision_Update 每帧 Chassis_Stop 把车锁死在蓝块前），
           且不发 $STOP，物块卡继续识别找红环。 */
        if (middle_align_done_ms && (now - middle_align_done_ms) >= MIDDLE_AFTER_ALIGN_MS)
        {
            BlockVision_EnableRingWatch(1U, 'R');   /* 清 middle_done + 切红环，不发STOP */
            middle_ring_watch = true;               /* 下面分支不再重复切 */
            (void)LineFollow_SetSpeed(360.0f);
            LineFollow_Start();
            robot_can.vision_enabled = 1U;
            middle_line_resumed = true;
        }
    }
    else
    {
        Chassis_Stop();
    }
    middle_watch_debug =
        (middle_block_ready ? 1U : 0U) |
        (middle_started ? 2U : 0U) |
        (line_follow.received_frames >= 3U ? 4U : 0U) |
        ((middle_line_resumed ? 3U : (BlockVision_MiddleStage() & 3U)) << 3) |
        ((line_follow.received_frames < 255U ? line_follow.received_frames : 255U) << 8) |
        ((block_vision.frames < 255U ? block_vision.frames : 255U) << 16) |
        ((line_follow.run_tx_frames < 255U ? line_follow.run_tx_frames : 255U) << 24);
#else
    /* 上电自动巡线；Mission 取放阶段会 PauseVision 让出底盘，
       物块视觉由 Mission 分阶段启用。手动接管时 vision_enabled=0。 */
    if (robot_can.vision_enabled)
    {
      LineFollow_Update();
    }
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
