/**
 * @file chassis.c
 *
 * @brief 底盘中间层
 *
 * @copyright SCNU-PIONEER (c) 2024-2025
 *
 */
#include "chassis.h"

#include "Devices/MOTOR/motor_headers.h"
#include "base/base_chassis.h"
#include "base/bsp_dwt.h"
#include "base/power_ctrl.h"
#include "base/referee.h"
#include "drv_conf.h"

#include "base/base_gimbal.h"
#include "base/power_ctrl.h"

#include "app/behaviour.h"
#include "app/bus_detect.h"
#include "app/gimbal.h"
#include "app/imu_bmi088.h"
#include "app/pid_lpf_param.h"

#include "algorithm/filter.h"
#include "algorithm/imu_fusion.h"
#include "algorithm/util.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#define VX_INDEX 0
#define VY_INDEX 1
#define WZ_INDEX 2

extern FDCAN_HandleTypeDef hfdcan1;
extern FDCAN_HandleTypeDef hfdcan2;
extern FDCAN_HandleTypeDef hfdcan3;

extern int8_t spin_direction;
extern TIM_HandleTypeDef htim11;

extern float yaw_rad;
extern float pitch_rad;
extern gimbal_ctrl_type_t gimbal_ctrl_type;

/*底盘过程量*/
chassis_state_t raw_state;       // 换系前
chassis_state_t transform_state; // 换系后

/*底盘俯仰角*/
float chassis_pitch = 0;
float chassis_pitch_prev = 0;

/*临时转向环*/
float chassis_yaw = 0;
float chassis_yaw_prev = 0;
/*底盘跟随*/
float max_wz_acc = 1.f;
int16_t chassis_follow_err_ang = 0;
int16_t yaw_delta = 0;
float w_z_ang = 0;
float move_vec_ang = 0;
float follow_yaw = 0;
float inv_yaw_rad = 0;
float closest_yaw_rad = 0;
#define DUAL_MOVE 0
#define ONE_MOVE 1
uint8_t move_type = DUAL_MOVE;
float tank_spin_gain = TANK_SPIN_GAIN * CHASSIS_TIM_FREQ;

/*陀螺平移*/
float yaw_rad_center_spin = 0;

/*是否需要以过渡态结束小陀螺的标志位*/
uint8_t need_pending_shut = DISABLE;

/*坦克模式取消换系标志位*/
uint8_t need_transform = ENABLE;

/*底盘缓启动标志*/
uint8_t chassis_reset_flag = 0;

/*pid结构体*/
pid_struct_t wz_torque_Stool_pid;
pid_struct_t tq_pid[2];

pid_struct_t fix_hip_pid[4];        // 固定腿
pid_struct_t wz_torque_LegW_pid[2]; // 转向双环
pid_struct_t anti_split_pid;        // 防劈叉环
pid_struct_t roll_imu_pid[2];       // roll控制
pid_struct_t leg_length_pid[2][2];  // 腿长控制双环

pid_struct_t chassis_follow_pid;
pid_struct_t chassis_vision_follow_pid;

/*底盘加速情况*/
accel_state_t accel_state = SPEED_NORMAL;
float max_acc = 0;

/*侧身默认角度 弧度制*/
float sideways_ang = PI / 4.f; // PI/4 rad

/*小陀螺功率多项式拟合参数*/
#if ROBOT_TYPE == WHEELLEGGED_INFANTRY
// float P_K[] =
// {1.37118243f,1.62585395f,-0.01604226f,0.00013414f,-0.00000037f};
#endif

/*底盘功率数据*/
chassis_power_lim_t chassis_power_lim = {
    .referee_power_buffer = 60,
    .expt_cap_energy_ratio = 0.8,
    .expt_referee_power_buffer = 20,
};

/*输入计数值*/
extern RAM_PERSIST float rocker_rx;
extern RAM_PERSIST float rocker_ry;

extern RAM_PERSIST float rocker_ly;
// // 底盘支持两个自由度运动时用这个
// #define W_Z_FOLLOW \
//   { \
//     move_type = DUAL_MOVE; \
//     chassis_follow_err_ang = \
//         (MACHINE_TYPE == CHASSIS_SLAVE) \
//             ? chassis_follow_err_ang \
//             : (int16_t)(yaw_ctrl_err - \
//                         get_minor_arc(yaw_rad, follow_yaw, 2.f * PI) * \
//                             ctrl_type_wz_k); \
//     if (robot->use_vision_flag) \
//       raw_state.w_z = pid_calc_deadband(&chassis_vision_follow_pid, \
//                                         (float)chassis_follow_err_ang, 0); \
//     else \
//       raw_state.w_z = pid_calc_deadband(&chassis_follow_pid, \
//                                         (float)chassis_follow_err_ang, 0); \
//   }

// // 底盘只支持一个自由度运动时用这个
// #define OPTIMAL_W_Z_FOLLOW \
//   { \
//     move_type = ONE_MOVE; \
//     follow_yaw += move_vec_ang; \
//     inv_yaw_rad = \
//         (yaw_rad - PI) < 0 ? (yaw_rad - PI + 2.f * PI) : (yaw_rad - PI); \
//     closest_yaw_rad = \
//         fabsf(get_minor_arc(yaw_rad, follow_yaw, 2.f * PI)) > \
//                 fabsf(get_minor_arc(inv_yaw_rad, follow_yaw, 2.f * PI)) \
//             ? inv_yaw_rad \
//             : yaw_rad; \
//     if (follow_yaw == yaw_rad_center) \
//       closest_yaw_rad = yaw_rad; \
//     if (!raw_state.v_x && raw_state.v_y) \
//       closest_yaw_rad = yaw_rad, follow_yaw = yaw_rad_center + PI / 2.f; \
//     chassis_follow_err_ang = \
//         (MACHINE_TYPE == CHASSIS_SLAVE) \
//             ? chassis_follow_err_ang \
//             : (int16_t)(yaw_ctrl_err - \
//                         get_minor_arc(closest_yaw_rad, follow_yaw, 2.f * PI)
//                         * \
//                             ctrl_type_wz_k); \
//     if (robot->use_vision_flag) \
//       raw_state.w_z = pid_calc_deadband(&chassis_vision_follow_pid, \
//                                         (float)chassis_follow_err_ang, 0); \
//     else \
//       raw_state.w_z = pid_calc_deadband(&chassis_follow_pid, \
//                                         (float)chassis_follow_err_ang, 0);

#define W_Z_FOLLOW                                                             \
  {                                                                            \
    raw_state.w_z =                                                            \
        -pid_calc_deadband(&chassis_follow_pid, 0,                             \
                           get_minor_arc(chassis_yaw, follow_yaw, 2.f * PI));  \
    ;                                                                          \
  };

/**
 * @brief 底盘机构初始化函数
 * @retval None
 */
void chassis_init(void) {
  robot_mechanical_parameters_init(); // 注意这里需要改变腿长的参数
  motors_t *motors = get_motors_ptr();
  // CAN1
  // ID		rxId		txId
  // 1		0xA1		0x0B  0x20B		0x301
  DM_motor_register(&motors->LF_hip, motor_model_DM_DM8009, MIT_TT, COM_CAN,
                    (uint32_t *)&HIP_MOTORS_HCAN, 2, RR_DM8009,
                    &LF_hip_lpf_init_val, M_CHASSIS);
  // 2		0xA2		0x0C  0x20C		0x302
  DM_motor_register(&motors->LB_hip, motor_model_DM_DM8009, MIT_TT, COM_CAN,
                    (uint32_t *)&HIP_MOTORS_HCAN, 3, RR_DM8009,
                    &LB_hip_lpf_init_val, M_CHASSIS);
  // 3		0xA3		0x0D  0x20D		0x303
  DM_motor_register(&motors->RF_hip, motor_model_DM_DM8009, MIT_TT, COM_CAN,
                    (uint32_t *)&HIP_MOTORS_HCAN, 1, RR_DM8009,
                    &RF_hip_lpf_init_val, M_CHASSIS);
  // 4		0xA4		0x0E  0x20E		0x304
  DM_motor_register(&motors->RB_hip, motor_model_DM_DM8009, MIT_TT, COM_CAN,
                    (uint32_t *)&HIP_MOTORS_HCAN, 4, RR_DM8009,
                    &RB_hip_lpf_init_val, M_CHASSIS);
  // CAN2
  //  1    0x141   0x280
  LK_QUAD_motor_register(&motors->R_wheel, motor_model_LK_QUAD_MF9025,
                         QUAD_CURR, COM_CAN, (uint32_t *)&WHEEL_MOTORS_HCAN, 1,
                         RR_MF9025, &R_wheel_lpf_init_val, M_CHASSIS);
  // 2    0x142   0x280
  LK_QUAD_motor_register(&motors->L_wheel, motor_model_LK_QUAD_MF9025,
                         QUAD_CURR, COM_CAN, (uint32_t *)&WHEEL_MOTORS_HCAN, 2,
                         RR_MF9025, &L_wheel_lpf_init_val, M_CHASSIS);

  fdcan_user_init(
      &HIP_MOTORS_HCAN,
      (uint32_t[]){rx_stdid_of(motors->LF_hip), rx_stdid_of(motors->LB_hip),
                   rx_stdid_of(motors->RF_hip), rx_stdid_of(motors->RB_hip)},
      0);
  fdcan_user_init(&WHEEL_MOTORS_HCAN,
                  (uint32_t[]){rx_stdid_of(motors->R_wheel),
                               rx_stdid_of(motors->L_wheel), 0, 0},
                  1);
#if USE_EXT_CAN_IMU
  ext_imu_can_init();
#endif

  set_motor_zero_angle(&motors->LF_hip, LF_HIP_HORIZONTAL_SCALE);
  set_motor_zero_angle(&motors->LB_hip, LB_HIP_HORIZONTAL_SCALE);
  set_motor_zero_angle(&motors->RF_hip, RF_HIP_HORIZONTAL_SCALE);
  set_motor_zero_angle(&motors->RB_hip, RB_HIP_HORIZONTAL_SCALE);

  // bmi08x_delay_us(50000,0);
  // clear_DM_motor_error(&HIP_MOTORS_HCAN);
  // disable_LK_motor_output(&WHEEL_MOTORS_HCAN,0xF);
  // bmi08x_delay_us(50000,0);
  // enable_DM_motor_output(&HIP_MOTORS_HCAN);
  // enable_LK_motor_output(&WHEEL_MOTORS_HCAN,0xF);
  // bmi08x_delay_us(50000,0);

  /*公有部分*/
  memcpy(&wz_torque_Stool_pid, &wz_torque_Stool_pid_init_val,
         sizeof(pid_struct_t));
  for (uint8_t i = 0; i < 4; i++) {
    memcpy(&fix_hip_pid[i], &fix_hip_pid_init_val, sizeof(pid_struct_t));
  }
  memcpy(&wz_torque_LegW_pid[0], &wz_torque_LegW_ang_pid_init_val,
         sizeof(pid_struct_t));
  memcpy(&wz_torque_LegW_pid[1], &wz_torque_LegW_omega_pid_init_val,
         sizeof(pid_struct_t));
  memcpy(&anti_split_pid, &anti_split_pid_init_val, sizeof(pid_struct_t));
  memcpy(&roll_imu_pid[0], &roll_ang_pid_init_val, sizeof(pid_struct_t));
  memcpy(&roll_imu_pid[1], &roll_spd_pid_init_val, sizeof(pid_struct_t));
  for (uint8_t i = 0; i < 2; i++) {
    memcpy(&leg_length_pid[i][0], &leg_length_ang_pid_init_val,
           sizeof(pid_struct_t));
    memcpy(&leg_length_pid[i][1], &leg_length_rpm_pid_init_val,
           sizeof(pid_struct_t));
    memcpy(&tq_pid[i], &tq_pid_init_val, sizeof(pid_struct_t));
  }
  memcpy(&chassis_follow_pid, &chassis_follow_pid_init_val,
         sizeof(pid_struct_t));
  memcpy(&chassis_vision_follow_pid, &chassis_vision_follow_pid_init_val,
         sizeof(pid_struct_t));
}
/**
 * @brief 底盘控制函数
 * @param rc_recv 遥控器指令结构体指针
 * @param robot 机器人结构体指针
 * @retval None
 */
float yaw_ctrl_err = 0;
void chassis_ctrl_loop(float dt, robot_t *robot) {
  motors_t *motors = get_motors_ptr();
  imu_data_t *imu = robot->chassis_imu_data;
  imu_data_t *ext_imu = robot->ext_imu;
  imu_data_t *chassis_imu = robot->chassis_imu_data;
  robot_state_t *exp_state = robot->expected_state,
                *cur_state = robot->current_state;
  UNUSED(imu);
  UNUSED(accel_state);
  UNUSED(ext_imu);
  float yaw_angle_range = span_of(motors->yaw);
  float pitch_angle_range = span_of(motors->pitch);
#if USE_REFEREE
  chassis_power_lim = (chassis_power_lim_t){
      .power_limit = game_robot_status.chassis_power_limit,
      .referee_power_buffer = power_heat_data.chassis_power_buffer,
  };
#else
  chassis_power_lim = (chassis_power_lim_t){
      .power_limit = 80.f,
      .referee_power_buffer = 60.f,
  };
#endif
  if (robot->use_supercap_flag)
    chassis_power_lim.expt_cap_energy_ratio = 0.2f;
  else
    chassis_power_lim.expt_cap_energy_ratio = 0.9f;

  // 立体几何计算chassis_pitch 单位rad
  // float temp_c_p = 0;
  // float yaw_motor_err = get_minor_arc(yaw_rad, yaw_rad_center,2.f * PI);
  // float del_pitch_ang = (PITCH_RR == 1)?(GIMBAL_PITCH_MOTOR_CENTER -
  // motors->pitch.real.raw_scale):
  //                                       (pitch_rad_center -
  //                                       (motors->pitch.real.abs_angle/PITCH_RR))
  //                                       / (2.f * PI) * IMU_RANGE;
  //                                       // 注:
  //                                       前倾为正值，若不是则更改center和abs_angle顺序
  // if (fabs(yaw_motor_err) > PI / 4 && fabs(yaw_motor_err) < 3 * PI / 4)
  //     temp_c_p = sinf(imu->eular.roll * (2.f*PI) / IMU_RANGE) / cosf(PI / 2 -
  //     yaw_motor_err);
  // else
  //     temp_c_p = sinf((imu->eular.pitch - (del_pitch_ang)) * (2.f*PI) /
  //     IMU_RANGE) / cosf(yaw_motor_err);
  // chassis_pitch = asinf(LIMIT_MIN_MAX(temp_c_p, -1, 1));
  // if (isnan(chassis_pitch))
  //     chassis_pitch = 0;
  // chassis_pitch = ext_imu->eular.pitch* (2.f*PI) / 8192.f; // IMU放底盘了
  chassis_pitch = chassis_imu->eular.pitch * (2.f * PI) / 8192.f;
  chassis_yaw = chassis_imu->eular.yaw * (2.f * PI) / 8192.f;
  // chassis_yaw = 0;

  // 输入值映射到机体期望
  // if (robot->robot_basic_mode == SEMIAUTO_MODE) {
  //   raw_state.v_x = s_curve(1.f, rocker_rx);
  //   raw_state.v_y = s_curve(1.f, rocker_ry);
  // } else {
  //   raw_state.v_x = s_curve(MAX_VX_SPEED, rocker_rx);
  //   raw_state.v_y = s_curve(MAX_VY_SPEED, rocker_ry);
  // }
  raw_state.v_x = s_curve(MAX_VX_SPEED, rocker_rx);
  raw_state.v_y = s_curve(MAX_VY_SPEED, rocker_ry);
  float max_vx_acc = NORMAL_ACC; // deta v 限制机体最大加速度
  float max_vy_acc = NORMAL_ACC;
#if !USE_REFEREE
  chassis_power_lim.real_cap_energy_ratio = 1.f;
#endif
  if (chassis_power_lim.real_cap_energy_ratio > HIGH_ENERGY_PERCENT) {
    max_vx_acc = RUSH_ACC;
    max_vy_acc = RUSH_ACC;
  }

  w_z_ang += cur_state->w_z * dt;
  if (gimbal_ctrl_type == USE_IMU)
    yaw_ctrl_err =
        get_minor_arc(cur_state->yaw_ang, exp_state->yaw_ang, 2.f * PI);
  else if (gimbal_ctrl_type == USE_MOTOR) // TODO:只靠电机数据做不到底盘跟随
    yaw_ctrl_err = get_minor_arc(get_gimbal_angle(motors, &motors->yaw) /
                                     span_of(motors->yaw) * 2.f * PI,
                                 exp_state->yaw_ang, 2.f * PI);
  move_vec_ang = atan2f(raw_state.v_y, raw_state.v_x);

  // DUAL_BOARDS
  // if (robot->robot_basic_mode == SEMIAUTO_MODE)
  //   follow_yaw = range_map(yaw_rad_center + PI / 4.f, 0, 2 * PI);
  // else
  //   follow_yaw = yaw_rad_center;

  yaw_delta = (MACHINE_TYPE == CHASSIS_SLAVE)
                  ? yaw_delta
                  : get_minor_arc(yaw_rad, yaw_rad_center, 2.f * PI) /
                        (2.f * PI) * 32767.f;

  // 根据tag变换w_z及acc 被动切换tag(behaviour.c中主动切换)
  static bool spin_center_lock = false;
  switch (robot->chassis_tag) {
  case C_STOP_MODE: // 断控模式
    chassis_state_clear(&raw_state);
    break;
  case C_LAUNCH_MODE: // 缓启动模式:wasd输入无效
    spin_center_lock = false;
    w_z_ang = 0;
    chassis_state_clear(&raw_state);
    break;
  case C_FOLLOW_MODE: // 跟随模式:默认的底盘跟随
  {
    spin_center_lock = false;
    if (need_pending_shut)
      yaw_ctrl_err = 0;
    if (fabsf(yaw_delta / 32767.f * 2.f * PI) < SPINNING_SHUT_DEADBAND)
      need_pending_shut = DISABLE;
    need_transform = ENABLE;
    // debug
    float yaw_step =
        CLAMP(sign(rocker_ly) * get_spinning_speed(cur_state) * tank_spin_gain,
              S_CURVE_RX_ACC);
    follow_yaw += yaw_step;
    LIMIT_MIN_MAX_ARC(follow_yaw, chassis_yaw + max_wz_acc,
                      chassis_yaw - max_wz_acc, 2.f * PI);
    follow_yaw = range_map(follow_yaw, -PI, PI);
    W_Z_FOLLOW;
    // raw_state.w_z = -sign(rocker_ly) * 6 * 0.25f;
    break;
  }
  case C_TANK_MODE: // 坦克模式:底盘不跟随头
    raw_state.v_y = 0;
    need_transform = DISABLE;
    raw_state.w_z =
        -sign(rocker_ly) * get_spinning_speed(cur_state) * tank_spin_gain;
    W_Z_FOLLOW;
    break;
  case C_FLY_MODE: // 飞坡模式:不同机器人的飞坡需要不同的特殊加速度
    if (robot->rush_flag)
      max_vx_acc = max_vy_acc = RUSH_ACC;
    else
      max_vx_acc = max_vy_acc = FLY_ACC;
    W_Z_FOLLOW;
    break;
  case C_SIDEWAYS_MODE: // 侧身模式:不同机器人侧对角度和加速度不同
    max_vx_acc = max_vy_acc = NOR_SIDEWAYS_ACC;
    follow_yaw = yaw_rad_center + sideways_ang;
    W_Z_FOLLOW;
    break;
  case C_SPIN_MODE: // 小陀螺模式:底盘不跟随头
    need_pending_shut = ENABLE;
    raw_state.w_z = spin_direction * 12.f /*get_spinning_speed(cur_state)*/ -
                    sqrtf(powf(raw_state.v_y, 2) + powf(raw_state.v_x, 2)) *
                        SPINNING_REDUCE_K;
    // LIMIT_MIN_MAX(raw_state.w_z, cur_state->w_z + max_wz_acc,
    //               cur_state->w_z - max_wz_acc);
    raw_state.v_x = /*SPINNING_MOVE_GAIN*/ raw_state.v_x *
                    (2 + cur_state->w_z / raw_state.w_z);
    if (!spin_center_lock) {
      yaw_rad_center_spin =
          range_map(chassis_yaw - PI / 2.f, -PI, PI); // 进入小陀螺前的yaw
      spin_center_lock = true;
    }
    if (range_map(chassis_yaw - yaw_rad_center_spin + 1.f * PI / 4.f, -PI, PI) >
        0)
      raw_state.v_x = -raw_state.v_x;
    break;
  case C_CREEP_MODE: // 匍匐模式:不同机器人需要加速度不同
    max_vx_acc = max_vy_acc = CREEP_ACC;
    W_Z_FOLLOW;
    break;
  case C_SNIPE_MODE: // 狙击模式:wasd输入不能改变底盘
    chassis_state_clear(&raw_state);
    break;
  default:
    break;
  }
  // 换系 使云台正前方为raw_state的正前方
  if (need_transform) {
    transform_state.v_x = raw_state.v_x;
    transform_state.v_y = 0;
    // if(move_type == DUAL_MOVE){
    //     float sin_yaw = sinf(yaw_rad - yaw_rad_center);
    //     float cos_yaw = cosf(yaw_rad - yaw_rad_center);
    //     transform_state.v_x = sin_yaw * raw_state.v_y + cos_yaw *
    //     raw_state.v_x; transform_state.v_y = cos_yaw * raw_state.v_y -
    //     sin_yaw * raw_state.v_x;
    // }
    // else{
    //     // transform_state.v_x =
    //     (raw_state.v_x)?(sign(cosf(move_vec_ang))*sqrtf(pow2f(raw_state.v_x)
    //     + pow2f(raw_state.v_y))):(raw_state.v_y); transform_state.v_x =
    //     raw_state.v_x; transform_state.v_y = 0;
    // }
    // float P = chassis_power_lim.power_limit;
    // LIMIT_MIN_MAX(P,0.f,150.f);
    // float wz_with_power_set =
    // P_K[4]*pow4f(P)+P_K[3]*pow3f(P)+P_K[2]*pow2f(P)+P_K[1]*P+P_K[0];
    // LIMIT_MIN_MAX(wz_with_power_set,0.f,70.f);
    // if(wz_with_power_set>fabsf(raw_state.w_z))
    // transform_state.w_z = raw_state.w_z;// 没到功率墙,不限
    // else transform_state.w_z = wz_with_power_set * sign(raw_state.w_z);
    transform_state.w_z = raw_state.w_z;
  } else {
    memcpy(&transform_state, &raw_state, sizeof(chassis_state_t));
  }

  // 微分法限加速度
  max_acc = sqrtf(pow2f(max_vx_acc) + pow2f(max_vy_acc));
  exp_state->v_x = transform_state.v_x;
  // LIMIT_MIN_MAX(transform_state.v_x, cur_state->v_x + max_acc,
  // cur_state->v_x - max_acc);
  exp_state->v_y = transform_state.v_y;
  exp_state->w_z = transform_state.w_z;
  if (exp_state->v_x - cur_state->v_x > 0.01f)
    accel_state = SPEED_FRONT;
  else if (exp_state->v_x - cur_state->v_x < -0.01f)
    accel_state = SPEED_BACK;
  else
    accel_state = SPEED_NORMAL;
  // exp_state->w_z = 0; // debug

#if (BOARDS_MODE && MACHINE_TYPE == CHASSIS_SLAVE) || !BOARDS_MODE
  if (robot->robot_basic_mode == NORMAL_MODE)
    // wheellegged_chassis_base_ctrl(robot, motors, &chassis_power_lim,
    //                               chassis_pitch, chassis_pitch_prev,
    //                               wz_torque_LegW_pid, &anti_split_pid,
    //                               tq_pid, leg_length_pid, roll_imu_pid, dt);
    wheellegged_ex_chassis_base_ctrl(robot, motors, &chassis_power_lim,
                                     chassis_pitch, chassis_pitch_prev,
                                     chassis_yaw, chassis_yaw_prev, tq_pid,
                                     leg_length_pid, roll_imu_pid, dt);
  // wheellegged_ex_chassis_base_ctrl(robot, motors, &chassis_power_lim,
  //                                  chassis_pitch, chassis_pitch_prev,
  //                                  chassis_yaw, chassis_yaw_prev, tq_pid,
  //                                  leg_length_pid, roll_imu_pid, dt);
  else if (robot->robot_basic_mode == SEMIAUTO_MODE)
    // stool_chassis_base_ctrl(robot, motors, &chassis_power_lim,
    // chassis_pitch,
    //                         &wz_torque_Stool_pid, tq_pid, leg_length_pid,
    //                         roll_imu_pid, dt);
    wheellegged_ex_chassis_base_ctrl(robot, motors, &chassis_power_lim,
                                     chassis_pitch, chassis_pitch_prev,
                                     chassis_yaw, chassis_yaw_prev, tq_pid,
                                     leg_length_pid, roll_imu_pid, dt);
#endif
  chassis_pitch_prev = chassis_pitch;
  chassis_yaw_prev = chassis_yaw;
}

void chassis_state_clear(chassis_state_t *state) {
  pid_reset(&wz_torque_Stool_pid);
  for (uint8_t i = 0; i < 4; i++) {
    pid_reset(&fix_hip_pid[i]);
  }
  pid_reset(&anti_split_pid);
  pid_reset(&chassis_follow_pid);
  pid_reset(&chassis_vision_follow_pid);
  for (uint8_t i = 0; i < 2; i++) {
    pid_reset(&roll_imu_pid[i]);
    pid_reset(&leg_length_pid[i][0]);
    pid_reset(&leg_length_pid[i][1]);
    pid_reset(&tq_pid[i]);
    pid_reset(&wz_torque_LegW_pid[i]);
  }

  w_z_ang = 0;
  need_pending_shut = DISABLE;

  // shutdown_all_motor();
  follow_yaw = chassis_yaw;
  state->v_x = 0, state->v_y = 0, state->w_z = 0;
}

/**
 * @brief 生成底盘小陀螺速度函数
 * @note
 * 当前方案的速度函数为周期函数,振幅增益SPINNING_CYCLE_K,小陀螺增益SPINNING_BASE_K,底盘移动期望增益SPINNING_REDUCE_K
 * @param cur_state 机器人当前状态指针
 * @retval None
 */
float get_spinning_speed(robot_state_t *cur_state) {
#if SPIN_DEBUG
  return 4.f; //(float)(game_robot_status.chassis_power_limit -
              // SPINNING_TEST_K);
#else
  static uint16_t spin_alg_cnt = 1;
  spin_alg_cnt = spin_alg_cnt > 65534 ? 1 : spin_alg_cnt + 1;
  return (sinf(log(spin_alg_cnt)) * SPINNING_CYCLE_K +
          sqrtf(chassis_power_lim.power_limit) * SPINNING_BASE_K -
          sqrtf(powf(cur_state->v_y, 2) + powf(cur_state->v_x, 2)) *
              SPINNING_REDUCE_K);
#endif
}
/**
 * @brief 判断底盘是否缓启动完成函数
 * @retval None
 */
uint8_t is_chassis_reseted(void) {
#if USE_CHASSIS_RESET
  chassis_reset_flag = FINISH;
#else
  chassis_reset_flag = FINISH;
#endif
  return chassis_reset_flag;
}
uint8_t *get_chassis_reset_flag_ptr(void) {
  is_chassis_reseted();
  return &chassis_reset_flag;
}
