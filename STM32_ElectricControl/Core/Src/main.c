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
  /* 上电低速直行找第二块：不启动巡线，物块视觉并行监听，第二块对准后直接停车。 */
  {
    ChassisVelocity middle_velocity = {120.0f, 0.0f, 0.0f};
    BlockVision_EnableMiddleWatch(1U);   /* K230 AUTO_RUN 用 session=1 */
    robot_can.vision_enabled = 0U;
    (void)Chassis_SetVelocity(&middle_velocity);
  }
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
    /* 上电第二块接近模式：不跑巡线；底盘保持 120mm/s 直行，
       物块视觉检测到第二块对准后直接 Chassis_Stop()。 */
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
