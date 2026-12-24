#ifndef _BASE_CHASSIS_H
#define _BASE_CHASSIS_H

#include "drv_conf.h"
#include HAL_INCLUDE

#include "algorithm/pid.h"
#include "algorithm/imu_fusion.h"
#include "Devices/MOTOR/motor_headers.h"
#include "base/power_ctrl.h"
#include "app/behaviour.h"
#include "algorithm/VMC.h"

/////////////////////////////////////////////////////////////////////////////
#define LegW_EX 0 // 上交建模则设置为1
// 关节电机零点确定值,为各大腿垂直z轴(一般是平行于地面)时的编码值
// 一拖四下 DM电机编码值为0-8192
#define LF_HIP_HORIZONTAL_SCALE 4416.f
#define LB_HIP_HORIZONTAL_SCALE 14734.f
#define RF_HIP_HORIZONTAL_SCALE 8629.f
#define RB_HIP_HORIZONTAL_SCALE 12029.f

#define hip_sit_cstr_theta (-30.f) // 蹲下姿态的限位值
// 实际机械给的限位可到45度
#define hip_std_cstr_theta (50.f) // 站立姿态的限位值
// 实际机械给的限位可到60度
#define START_L0 0.15f  // 启动腿长
#define NORMAL_L0 0.20f // 默认腿长
#define MIN_L0 0.10f
#define MAX_L0 0.34f
#define L0_SOFT_SPEED 0.07f

// 腿长位置环参数
#define L0_PID0_NORMAL_KP 15.f
#define L0_PID0_JUMP_KP 5.f
#define L0_PID0_LAUNCH_KP 25.f

// 跳跃期望
#define EXP_STRETCH_L0 0.45f // 这个调大pid闭环出来则跳得高
#define EXP_SHRINK_L0 0.15f // 这个调小则缩腿快
#define EXP_AFTER_STRETCH_L0 0.20f 

#define F_N_MIN 10.f // 离地检测阈值 支持力小于此值则认为摩擦力不足以驱动轮毂

#define D_WHEEL (0.200f)        ///< diameter of wheel in meter
// #define D_WHEEL (0.232f)        ///< diameter of wheel in meter
#define R_WHEEL (D_WHEEL / 2.f) ///< radius of wheel in meter
#define C_WHEEL (PI * D_WHEEL) ///< circumference of wheel in meter

#define MASS_WHEEL (0.880f + 0.500f)      ///< mass of wheel in kg
// #define MASS_WHEEL (0.963f + 0.8f)      ///< mass of wheel in kg

#define MASS_B (11.52f)          ///< mass of base in kg

#define CHASSIS_WIDTH 0.30f ///< width of chassis in meter

#define KXY_FRONT 0.344f ///< front wheels X+Y(distance,m)
#define KXY_BACK 0.344f  ///< back wheels X+Y(distance,m)
#define K_XY 0.352295f   ///< wheels X+Y(distance,m)
#define K_W 0.505f      ///<  chassis width
#define K_R (K_W/2.f)

#define R_CHASSIS (0.3f) ///< radius of chassis in meter
/////////////////////////////////////////////////////////////////////////////
typedef union {
  struct{
    float kx,kq,kdx,kdq;
  };
  float _[4];
} LQR_paramForStool_t;
typedef union {
  struct {
    float x;
    float dx;
    float q;
    float dq;

    float prev_q;
    float prev_dx;
  };
  float _[6];
} LQR_stateForStool_t;
typedef union {
  struct{
    float F;
  };
  float _[1];
} LQR_outForStool_t;

/*LQR参数*/
typedef union {
  struct{
    float phi0_w,dphi0_w,x_w,dx_w,q_w,dq_w; // 轮毂影响因子
    float phi0_p,dphi0_p,x_p,dx_p,q_p,dq_p; // 腿角影响因子
  };
  float _[2][6];
} LQR_paramForLegW_t;
/*状态向量*/
typedef union {
  struct {
    float phi0;  // 腿等效摆杆角度,左右均以腿往后打时为正
    float dphi0;
    float x;
    float dx;
    float q;
    float dq;
  };
  float _[6];
} LQR_stateForLegW_t; 
/*输出向量*/
typedef union {
  struct{
    float Tw;
    float Tq;
  };
  float _[2];
} LQR_outForLegW_t;

/*LQR参数*/
typedef union {
  struct{
    float x_wl,dx_wl,yaw_wl,dyaw_wl,phil_wl,dphil_wl,phir_wl,dphir_wl,q_wl,dq_wl; // 左轮毂影响因子
    float x_wr,dx_wr,yaw_wr,dyaw_wr,phil_wr,dphil_wr,phir_wr,dphir_wr,q_wr,dq_wr; // 左轮毂影响因子
    float x_pl,dx_pl,yaw_pl,dyaw_pl,phil_pl,dphil_pl,phir_pl,dphir_pl,q_pl,dq_pl; // 左腿影响因子
    float x_pr,dx_pr,yaw_pr,dyaw_pr,phil_pr,dphil_pr,phir_pr,dphir_pr,q_pr,dq_pr; // 右腿影响因子
  };
  float _[4][10];
} LQR_paramForLegW_EX_t;
/*状态向量*/
typedef union {
  struct {
    float x;float dx;
    float yaw;float dyaw;
    float phil;float dphil;
    float phir;float dphir;
    float q;float dq;
  };
  float _[10];
} LQR_stateForLegW_EX_t; 
/*输出向量*/
typedef union {
  struct{
    float Twl;float Twr;
    float Tql;float Tqr;
  };
  float _[4];
} LQR_outForLegW_EX_t;
typedef struct{
  float L_wheel;
  float R_wheel;
  float LB_hip;
  float LF_hip;
  float RF_hip;
  float RB_hip;
}chassis_outForLegW_t;
typedef struct{
  float L_wheel;
  float R_wheel;
  float LB_hip;
  float LF_hip;
  float RF_hip;
  float RB_hip;
}chassis_outForStool_t;
/**
 * @brief 机器人左右腿编号
 * @note 稽器人坐标系定义:
 *         ↑x             电池屁股
 *         |      phi_4 ↘   ↓   ↙ phi_1
 *  y <————·              |     |
 *          z     左腿->  |——————| <-右腿
 *                        |     |
 *                phi_1 ↗   ↑   ↖ phi_4
 *                         主控
 * @attention 若主控为前方则乘-1(二维旋转180的旋转矩阵)
 */

// 腿控制量
typedef struct{
  float Tq;       // 摆杆切向力矩
  float Td;       // 摆杆径向力矩

  float L_exp;    // 摆杆期望突变
}leg_ctrl_t;

// 腿状态量
/**
 * @note 视图
 *  VMC建图坐标系:
 *  ↑ y
 *  |             5 phi0
 *  ·——-> x    L2  /·\  L3
 *                /   \
 *        phi2 2 /     \ 3 phi3
 *           L1  \_____/  L4
 *        phi1 1   L5   4 phi4
 */
typedef struct{
  // 初级反馈量
  float phi_1, phi_4;   // 实际髋关节角
  float dphi_1, dphi_4; // 实际髋关节角速度
  float T_1, T_4;       // 实际髋关节力矩

  // 二级反馈量
  float phi_2, phi_3; // 实际大小腿角
  // 三级反馈量
  float vq, vd;       // 五连杆末端切向径向速度
  float Tq, Td;       // 实际摆杆切向径向力矩
  float phi_0, L_0;   // 五连杆末端位置(极坐标表示)

  // 变换矩阵
  quad_vec_t J, R, M; // 五连杆变换矩阵

  // 其他量
  float leg_a_q;
  float leg_a_d;
  float leg_ddx;
}leg_state_t;

void chassis_clear_data(void);

HAL_StatusTypeDef wheellegged_chassis_base_ctrl(
  robot_t *robot, motors_t* motors,
  chassis_power_lim_t *pow_lim,
  float chassis_pitch,float chassis_pitch_prev,
  pid_struct_t wz_pid[2], pid_struct_t *anti_split_pid, pid_struct_t tq_pid[2], pid_struct_t leg_length_pid[2][2], pid_struct_t roll_imu_pid[2],
  float chassis_dt
); 
HAL_StatusTypeDef wheellegged_ex_chassis_base_ctrl(
  robot_t *robot, motors_t* motors,
  chassis_power_lim_t *pow_lim,
  float chassis_pitch,float chassis_pitch_prev,
  float chassis_yaw,float chassis_yaw_prev,
  pid_struct_t tq_pid[2], pid_struct_t leg_length_pid[2][2], pid_struct_t roll_imu_pid[2],
  float chassis_dt
); 
HAL_StatusTypeDef stool_chassis_base_ctrl(
  robot_t *robot, motors_t* motors,
  chassis_power_lim_t *pow_lim,
  float chassis_pitch,
  pid_struct_t *wz_pid, pid_struct_t tq_pid[2], pid_struct_t leg_length_pid[2][2], pid_struct_t roll_imu_pid[2],
  float chassis_dt
); 

#endif
