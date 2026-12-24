#ifndef SHOOTER_H
#define SHOOTER_H

#include "drv_conf.h"
#include HAL_INCLUDE
#include "Base/rc.h"
#include "Devices/MOTOR/motor_headers.h"
#include "behaviour.h"

#if 0
#define GUUUUUUUUUUUUUUUUUUUUUUUUUUUU
#define shooter_init shooter42_init
#define shooter_ctrl_loop(_rc_, _probot_) shooter42_ctrl_loop(_rc_, _probot_)

#define STUCK_FORWARD -1

#define DIAL_RPM 135.f // 135 20Hz
#define DIAL_TEST_RPM 135.f

#define FRIC_RPM 6350.f
#define FRIC_TEST_RPM 2000.f

#define SHOOT_SPEED_DEC 0.90f

#define ONE_SHOOT_ANG -0.77338f // 调参

#define MIN_SHOOT_HEAT 30
#define MIN_ONE_SHOOT_HEAT 90

#else
#define shooter_init() shooter17_init()
#define shooter_ctrl_loop(_rc_, _probot_) shooter17_ctrl_loop(_rc_, _probot_)

#define DEFAULT_SHOOT_SPEED 23.0f
#define MAX_SHOOT_SPEED 30.0f
#define D_FRIC 0.06f // m
#define C_FRIC (D_FRIC * PI)

#define DIAL_RR (5.f / 2.f)

#define STUCK_MAX_TIME_CNT 10
#define SINGLE_STUCK_MAX_TIME_CNT 200
#define STUCK_SPEED 8
#define STUCK_CURRENT 2.0f // 安培
#define STUCK_RESTORE_RPM -81
#define STUCK_REVERSE_TIME_CNT 30
#define STUCK_FORWARD -1
#define STUCK_REVERSE 1

#define S_CURVE_DIAL_ACC 0.5f

#define C_FRIC_WHEEL (0.06f * PI)
#define C_PUSHER_DIAL (0.08f * PI)

#define DIAL_RPM 135.f // 135 20Hz
#define DIAL_TEST_RPM 135.f

// 该值下 观测枪管测速为23.7左右
#define FRIC_RPM 5900
// (DEFAULT_SHOOT_SPEED / C_FRIC * 60.f) // 不带减速箱的rpm
#define FRIC_TEST_RPM 2000.f

#define ONE_SHOOT_ANG -0.763379991f // 调参 使用abs_angle相减

#define MIN_SHOOT_HEAT 30
#define MIN_ONE_SHOOT_HEAT 90

#endif

void shooter42_init(void);
HAL_StatusTypeDef shooter42_ctrl_loop(float dt, robot_t *robot);

void shooter17_init(void);
HAL_StatusTypeDef shooter17_ctrl_loop(float dt, robot_t *robot);

uint8_t get_single_shooting_flag(void);
uint8_t *get_heat_enable_flag_ptr(void);

#endif
