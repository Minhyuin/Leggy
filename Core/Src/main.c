/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2024 STMicroelectronics.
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
#include "crc.h"
#include "dma.h"
#include "fatfs.h"
#include "fdcan.h"
#include "i2c.h"
#include "memorymap.h"
#include "octospi.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "usb_device.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "drv_conf.h"
#include "devices/BMI088/BMI088driver.h"

#include "FreeRTOS.h"
#include "task.h"
#include "robot_task.h"

#include "app/robot.h"
#include "app/graphic_draw.h"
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
void PeriphCommonClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
// void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
// {
// 	if (htim == &DETECT_TIM_HANDLE) {  // 10Hz
//    diag_slow_time_cycle();
// 	}
// 	if (htim == &IMU_TIM_HANDLE) {  // 1000Hz
//    //Test0_Point_Start();
//    robot_imu_tim_cycle();
//    //Test0_Point_Stop();
// 	}
// 	if (htim == &M_TIM_HANDLE){  // 200Hz
//    robot_m_tim_cycle();
// 	}
// 	if (htim == &H_TIM_HANDLE) {  // 500Hz
//    //Test1_Point_Start();
//    robot_h_tim_cycle(); 
//    //Test1_Point_Stop();
// 	}
// }
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
	disable_all_it();
  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */
	#if 0



  
	      :::::::::       :::::::::::       ::::::::       ::::    :::       ::::::::::       ::::::::::       :::::::::
     :+:    :+:          :+:          :+:    :+:      :+:+:   :+:       :+:              :+:              :+:    :+:
    +:+    +:+          +:+          +:+    +:+      :+:+:+  +:+       +:+              +:+              +:+    +:+ 
   +#++:++#+           +#+          +#+    +:+      +#+ +:+ +#+       +#++:++#         +#++:++#         +#++:++#:   
  +#+                 +#+          +#+    +#+      +#+  +#+#+#       +#+              +#+              +#+    +#+   
 #+#                 #+#          #+#    #+#      #+#   #+#+#       #+#              #+#              #+#    #+#    
###             ###########       ########       ###    ####       ##########       ##########       ###    ###  	





	#endif
  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* Configure the peripherals common clocks */
  PeriphCommonClock_Config();

  /* USER CODE BEGIN SysInit */
  
  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_FDCAN1_Init();
  MX_FDCAN2_Init();
  MX_FDCAN3_Init();
  MX_I2C1_Init();
  MX_OCTOSPI2_Init();
  MX_SPI2_Init();
  MX_SPI3_Init();
  MX_SPI6_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM5_Init();
  MX_TIM6_Init();
  MX_TIM7_Init();
  MX_TIM12_Init();
  MX_TIM13_Init();
  MX_TIM14_Init();
  MX_UART5_Init();
  MX_UART7_Init();
  MX_UART8_Init();
  MX_UART9_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_USART3_UART_Init();
  MX_USART10_UART_Init();
  MX_CRC_Init();
  MX_FATFS_Init();
  MX_USB_DEVICE_Init();
  MX_I2C2_Init();
  /* USER CODE BEGIN 2 */
	/*Be sure to place MX_DMA_Init() before MX_USARTx_UART_Init()*/
  DWT_Init(CORE_FREQ); // DWT init in begining

  __HAL_TIM_DISABLE_IT(&H_TIM_HANDLE,TIM_IT_UPDATE);
  __HAL_TIM_DISABLE_IT(&M_TIM_HANDLE,TIM_IT_UPDATE);
  __HAL_TIM_DISABLE_IT(&DETECT_TIM_HANDLE,TIM_IT_UPDATE);

  /* Timer Configuration */
  M_TIM_HANDLE.Instance->ARR = 1e4f / M_TIM_FREQ - 1; // 500hz
  M_TIM_HANDLE.Instance->PSC = 27500 - 5;
  H_TIM_HANDLE.Instance->ARR = 1e4f / H_TIM_FREQ - 1; // 500hz
  H_TIM_HANDLE.Instance->PSC = 27500 - 5;
  DETECT_TIM_HANDLE.Instance->ARR = 1e4f / DETECT_TIM_FREQ - 1; // 10hz
  DETECT_TIM_HANDLE.Instance->PSC = 27500 - 5;

  DELAY_TIM_HANDLE.Instance->ARR = 4294967295; // (uint32_t MAX)
  DELAY_TIM_HANDLE.Instance->PSC = DELAY_TIM_MAX_FREQ / 1e6f - 1; // CNT每1us加1

  /*disable imu heat ctrl*/
  HAL_TIM_PWM_Start(&IMU_HEATER_HANDLE,IMU_HEATER_TIM_CHANNAL);
  IMU_HEATER_HANDLE.Instance->CCR1 = 0;

  /*enable beep*/
	 __HAL_TIM_SetCompare(&BEEP_TIM_HANDLE, BEEP_TIM_CHANNAL, 0);
	 HAL_TIM_PWM_Start(&BEEP_TIM_HANDLE,BEEP_TIM_CHANNAL);

  /*enable magazine*/
  __HAL_TIM_SetCompare(&MAGAZINE_TIM_HANDLE, MAGAZINE_TIM_CHANNAL, 0);
  HAL_TIM_PWM_Start(&MAGAZINE_TIM_HANDLE,MAGAZINE_TIM_CHANNAL);

  robot_init();
	
	#if OS_ENABLE
  __HAL_TIM_DISABLE_IT(&M_TIM_HANDLE,TIM_IT_UPDATE);
  __HAL_TIM_DISABLE_IT(&H_TIM_HANDLE,TIM_IT_UPDATE);
	__HAL_TIM_DISABLE_IT(&IMU_TIM_HANDLE,TIM_IT_UPDATE);
  __HAL_TIM_DISABLE_IT(&DETECT_TIM_HANDLE,TIM_IT_UPDATE);

  task_create();
  #else
	HAL_TIM_Base_Start_IT(&DETECT_TIM_HANDLE);
  HAL_TIM_Base_Start_IT(&M_TIM_HANDLE);
  HAL_TIM_Base_Start_IT(&H_TIM_HANDLE);
  HAL_TIM_Base_Start_IT(&IMU_TIM_HANDLE);
  #endif 
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    robot_main_loop();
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

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 12;
  RCC_OscInitStruct.PLL.PLLN = 275;
  RCC_OscInitStruct.PLL.PLLP = 1;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_1;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief Peripherals Common Clock Configuration
  * @retval None
  */
void PeriphCommonClock_Config(void)
{
  RCC_PeriphCLKInitTypeDef PeriphClkInitStruct = {0};

  /** Initializes the peripherals clock
  */
  PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_OSPI|RCC_PERIPHCLK_USB
                              |RCC_PERIPHCLK_SPI6|RCC_PERIPHCLK_SPI3
                              |RCC_PERIPHCLK_SPI2;
  PeriphClkInitStruct.PLL2.PLL2M = 2;
  PeriphClkInitStruct.PLL2.PLL2N = 40;
  PeriphClkInitStruct.PLL2.PLL2P = 4;
  PeriphClkInitStruct.PLL2.PLL2Q = 4;
  PeriphClkInitStruct.PLL2.PLL2R = 2;
  PeriphClkInitStruct.PLL2.PLL2RGE = RCC_PLL2VCIRANGE_3;
  PeriphClkInitStruct.PLL2.PLL2VCOSEL = RCC_PLL2VCOWIDE;
  PeriphClkInitStruct.PLL2.PLL2FRACN = 0;
  PeriphClkInitStruct.PLL3.PLL3M = 2;
  PeriphClkInitStruct.PLL3.PLL3N = 16;
  PeriphClkInitStruct.PLL3.PLL3P = 4;
  PeriphClkInitStruct.PLL3.PLL3Q = 4;
  PeriphClkInitStruct.PLL3.PLL3R = 2;
  PeriphClkInitStruct.PLL3.PLL3RGE = RCC_PLL3VCIRANGE_3;
  PeriphClkInitStruct.PLL3.PLL3VCOSEL = RCC_PLL3VCOWIDE;
  PeriphClkInitStruct.PLL3.PLL3FRACN = 0;
  PeriphClkInitStruct.OspiClockSelection = RCC_OSPICLKSOURCE_PLL2;
  PeriphClkInitStruct.Spi123ClockSelection = RCC_SPI123CLKSOURCE_PLL2;
  PeriphClkInitStruct.UsbClockSelection = RCC_USBCLKSOURCE_PLL3;
  PeriphClkInitStruct.Spi6ClockSelection = RCC_SPI6CLKSOURCE_PLL3;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM4 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM4) {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */
  if (htim == &DETECT_TIM_HANDLE) {  // 10Hz
   diag_slow_time_cycle();
	}
	if (htim == &IMU_TIM_HANDLE) {  // 1000Hz
   //Test0_Point_Start();
   robot_imu_tim_cycle();
   //Test0_Point_Stop();
	}
	if (htim == &M_TIM_HANDLE){  // 200Hz
   robot_m_tim_cycle();
	}
	if (htim == &H_TIM_HANDLE) {  // 500Hz
   //Test1_Point_Start();
   robot_h_tim_cycle(); 
   //Test1_Point_Stop();
	}
  /* USER CODE END Callback 1 */
}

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

#ifdef  USE_FULL_ASSERT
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
