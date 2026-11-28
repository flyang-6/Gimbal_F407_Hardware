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
/* Includes ------------------------------------------------------------------*/
extern "C" {
    #include "main.h"
    #include "cmsis_os2.h"
    #include "i2c.h"
    #include "tim.h"
    #include "usart.h"
    #include "gpio.h"
    #include "FreeRTOS.h" // Add this
    #include "task.h"     // Add this
}
#include <cstdio> // Add this (outside the extern "C" block)
#include "i_imu.h"   // C++ interface for IIMU / MPU6050 (must stay outside extern "C")
#include "bsp_uart.h"
#include "bsp_bt.h"   // BSP: HC-05 bluetooth on USART2
#include "bsp_log.h" // BSP: non-blocking printf over USART1
#include "app_servo_test.h"
#include "app_console.h"
#include "app_control.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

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
extern "C" void MX_FREERTOS_Init(void); // defined in freertos.c (C linkage)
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
  MX_I2C1_Init();
  MX_TIM1_Init();
  MX_USART1_UART_Init();
   /* USER CODE BEGIN 2 */

  /* 串口缓冲必须先初始化, 否则第一次 printf 没有队列可写 */
  BspUart_Init();

  /* 蓝牙 HC-05 (USART2) 开始接收 */
  BspBt_Init();

  /* 舵机: 启动 PWM 并回中位。必须在 MX_TIM1_Init() 之后调用。 */
  if (!ServoAppInit()) {
      LOGF("Servo init failed!\r\n");
  }

  extern IIMU* imu;
  extern void ImuTestTask(void *argument);

  imu = new MPU6050();

  /* 重试 5 次: MPU6050 上电后要几十毫秒才稳定, 一次性读 ID 常常 NACK。
     没有重试的话, 一次失败就整个 IMU 任务都不建, 表现为"永远没有角度数据"。 */
  bool imu_ok = false;
  for (int attempt = 0; attempt < 5 && !imu_ok; ++attempt) {
      imu_ok = imu->Init();
      if (!imu_ok) {
          HAL_Delay(100);
      }
  }

  if (imu_ok) {
      HAL_Delay(1000);
      imu->CalibrateGyro();
  } else {
      LOGF("MPU6050 not found, IMU task skipped\r\n");
  }

  /* 注意: xTaskCreate 会进 FreeRTOS 临界区并把 BASEPRI 置成
     configMAX_SYSCALL_INTERRUPT_PRIORITY, 而调度器启动前 uxCriticalNesting
     不会归零, BASEPRI 也就不会恢复, 会把 SysTick(优先级 15) 和 USART1
     (优先级 5) 一起屏蔽。结果是 HAL_GetTick() 永远不涨、所有 HAL 超时
     永不触发、串口一个字节都发不出去。
     所以: 所有依赖 HAL 超时/SysTick 的初始化, 必须放在第一次 xTaskCreate 之前。 */
  xTaskCreate(ServoTestTask, "ServoTest", 1024, NULL, 4, NULL);

  /* IMU 任务无论初始化成功与否都要建:
     任务内部会每 0.5s 重试初始化, 上电时传感器没准备好也能自愈。 */
  xTaskCreate(ImuTestTask, "ImuTest", 1024, NULL, 3, NULL);

  /* 串口命令行: 最后一个建, 优先级最低, 不抢控制任务的时间 */
  xTaskCreate(ConsoleTask, "Console", 1024, NULL, 2, NULL);

  /* 控制任务: 优先级最高(5), 自己在任务里启动 200Hz 节拍 */
  xTaskCreate(ControlTask, "Control", 1024, NULL, 5, NULL);
  
  /* USER CODE END 2 */

  /* Init scheduler */
  osKernelInitialize();  /* Call init function for freertos objects (in cmsis_os2.c) */
  MX_FREERTOS_Init();

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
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

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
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
     ex: LOGF("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
