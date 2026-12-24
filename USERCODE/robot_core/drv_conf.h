/**
 * @file drv_conf.h
 *
 * @brief 机器人主要配置
 *
 * @copyright SCNU-PIONEER (c) 2024-2025
 *
 */
#ifndef _DRV_CONF_H
#define _DRV_CONF_H

#ifdef __cplusplus
extern "C" {
#endif

#define HAL_INCLUDE "stm32h7xx_hal.h" ///< define HAL header
#define CAN_INCLUDE "base/drv_can.h"  ///< define CAN header
#include "main.h"
#include "stdio.h"
#include "tools/paper_airplane.h"

/*-----------------------------------------------------------------*/
///< OS_ENABLE 置1时使用操作系统
#define OS_ENABLE 0

#define CORE_FREQ (550)        // Mhz
#define MAIN_FREQ (10.f)       // 要用test_point结合示波器测出
#define TIM13_IT_FREQ (10.f)   // 10hz(bus_detect定时器)
#define TIM14_IT_FREQ (1000.f) // 1000Hz IMU特供
#define TIM6_IT_FREQ (700.f)   // 500hz(中速定时器)
#define TIM7_IT_FREQ (500.f)   // 500hz(高速定时器)

#define M_TIM_FREQ TIM6_IT_FREQ
#define H_TIM_FREQ TIM7_IT_FREQ
#define IMU_TIM_FREQ TIM14_IT_FREQ
#define DETECT_TIM_FREQ TIM13_IT_FREQ

#define TEST_TIM_FREQ M_TIM_FREQ
#define STATE_TIM_FREQ H_TIM_FREQ

#define CHASSIS_TIM_FREQ M_TIM_FREQ
#define GIMBAL_TIM_FREQ H_TIM_FREQ
#define SHOOTER_TIM_FREQ M_TIM_FREQ

// 注意DELAY_TIM_HANDLE挂载在哪个APB上
#define DELAY_TIM_HANDLE htim5
#define DELAY_TIM_MAX_FREQ 275000000.f

#define M_TIM_HANDLE htim6
#define H_TIM_HANDLE htim7
#define IMU_TIM_HANDLE htim14
#define DETECT_TIM_HANDLE htim13

#define IMU_HEATER_HANDLE htim3
#define IMU_HEATER_TIM_CHANNAL TIM_CHANNEL_4

#define BEEP_TIM_HANDLE htim12
#define BEEP_TIM_CHANNAL TIM_CHANNEL_2

#define MAGAZINE_TIM_HANDLE htim2
#define MAGAZINE_TIM_CHANNAL TIM_CHANNEL_1

#define LED_SPI_HANDEL hspi6

// #define WS2812_TIM_HANDLE htim1
// #define WS2812_TIM_CHANNAL TIM_CHANNEL_1
// 此版本ws2812使用spi驱动

// 需要在CubeMX中定义TEST_PIN_GPIO_Port和TEST_PIN_Pin
#define Test0_Point_Start()                                                    \
  HAL_GPIO_TogglePin(TEST_PIN0_GPIO_Port, TEST_PIN0_Pin)
#define Test0_Point_Stop() Test0_Point_Start()
#define Test0_Point() Test0_Point_Start(), Test0_Point_Start()

#define Test1_Point_Start()                                                    \
  HAL_GPIO_TogglePin(TEST_PIN1_GPIO_Port, TEST_PIN1_Pin)
#define Test1_Point_Stop() Test1_Point_Start()
#define Test1_Point() Test1_Point_Start(), Test1_Point_Start()

#define UART_DEBUG 1
#if UART_DEBUG == 1

// #pragma diag_suppress 870, 546, 174
#define print(...) printf(__VA_ARGS__)
#else
#define print(...) //

#endif
/*-----------------------------------------------------------------*/
#define USE_RC_UART 1
#if USE_RC_UART == 1
#define RC_UART UART5
#define RC_UART_HANDLE huart5
#endif

// 两者占用同一个串口 不能同时开
#define USE_VT_RC_UART 0
#if USE_VT_RC_UART == 1
#define VT_RC_UART USART1
#define VT_RC_UART_HANDLE huart1
#endif
#define USE_VOFA_UART 0
#if USE_VOFA_UART == 1
#define VOFA_UART USART1
#define VOFA_UART_HANDLE huart1
#endif

#define USE_REFEREE_UART 1
#if USE_REFEREE_UART == 1
#define REFEREE_UART UART7
#define REFEREE_UART_HANDLE huart7
#define REFEREE_ASYNC_SEND 1
#endif

#define USE_SUPER_CAP 1
#if USE_SUPER_CAP == 1
#define SUPER_CAP_CAN_HANDLE hfdcan1
#define CAP_CAN_FILTER_NUM 12
#endif

#define USE_EXT_CAN_IMU 1
#if USE_EXT_CAN_IMU == 1
#define IMU_USE_CAN FDCAN2
#define IMU_USE_CAN_HANDLE hfdcan2
#endif

#define USE_EXT_IMU_UART 0
#if USE_EXT_IMU_UART == 1
#define EXT_IMU_UART UART8
#define EXT_IMU_UART_HANDLE huart8
#endif

/*-----------------------------------------------------------------*/
#ifndef RAM_PERSIST
#define RAM_PERSIST ///< 不用 RAM_PERSIST 以后研究研究可能用上
// #define RAM_PERSIST __attribute__((section("NO_INIT"),zero_init))  ///< marco
// to avoid variable initialized at reset

#endif

#include "math.h" ///< math库
#include "stdarg.h"
#include "stdbool.h" ///< bool类型定义
#include "stdint.h"  ///< int类型定义
#include "stdio.h"
#include "stdlib.h" ///< stdlib库
#include "string.h" ///< string库

#define _DEBUG 1 ///< enable debug function

#if defined(__CC_ARM)
#pragma anon_unions
#endif
/*-----------------------------------------------------------------*/
#define C2G_INTERACT_TIM_FREQ M_TIM_FREQ
#define G2C_INTERACT_TIM_FREQ H_TIM_FREQ

#define BOARDS_MODE 0 ///< 是否存在于多板系统中

#define CHASSIS_SLAVE 1
#define GIMBAL_MASTER 0

#if BOARDS_MODE

#define MACHINE_TYPE CHASSIS_SLAVE ///< 选择上下板

#if MACHINE_TYPE == GIMBAL_MASTER
#define BOARDS_INTERACT_CAN CAN1
#define BOARDS_INTERACT_CAN_HANDLE hcan1
#define INTERACT_TIM_FREQ G2C_INTERACT_TIM_FREQ
#else
#define BOARDS_INTERACT_CAN CAN3
#define BOARDS_INTERACT_CAN_HANDLE hcan3
#define INTERACT_TIM_FREQ C2G_INTERACT_TIM_FREQ
#endif
#else

#define MACHINE_TYPE GIMBAL_MASTER ///< 单板控制下默认放在头部

#endif

#define G2C_CAN_BASE_ID 0x010
#define C2G_CAN_BASE_ID 0x020
/*-----------------------------------------------------------------*/
#define MOTOR_CAN_ENABLE 1
#define NO_MOTOR_PROTECT 0 ///< 电机掉线也不断控
#define USE_TEST_FILE 0    ///< 测试功能启用文件test.c

#define USE_REFEREE 0       ///< 是否使用裁判系统
#define READY_FOR_BATTLE 0  ///< 为0不会触发阵亡检测
#define USE_DT7_WHEEL 0     ///< 如果DT7遥控器拨轮坏了就置零不启用
#define USE_GIMBAL_RESET 0  ///< 使能云台缓启动
#define USE_CHASSIS_RESET 0 ///< 使能底盘缓启动
#define USE_CENTER_FIRE 0   ///< 使能中心火控
#define SPIN_DEBUG 1        ///< 给视觉调试的时候置1得到匀速小陀螺
#define POWER_LIMIT 0       ///< 是否受功率限制

#define USE_ASR 0
#define USE_WS2812 0
/**
 * @name 步兵户籍-始于2024
 */
#define POOR_INFANTRY 0
#define OMNI_INFANTRY 1
#define BELOW_INFANTRY 2
#define STOOL_INFANTRY 3
#define WHEELLEGGED_INFANTRY 4
#define SWERVE_INFANTRY 5
#define HERO 6

#define ROBOT_TYPE WHEELLEGGED_INFANTRY

#define GENERAL_NUM_OF_WHEEL 4
#define BALANCED_NUM_OF_WHEEL 2

/**
 * @note  对于不同的底盘,需要做的适配就在base_drv/base_chassis.c中编写,
 */
/*-----------------------------------------------------------------*/

/*-----------------------------------------------------------------*/

#ifdef __cplusplus
}
#endif

#endif
