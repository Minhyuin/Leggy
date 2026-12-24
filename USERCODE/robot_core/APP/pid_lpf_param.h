#ifndef _PID_LFP_PARAM_H
#define _PID_LFP_PARAM_H

#include "algorithm/pid.h"
#include "algorithm/pid_leso.h"
#include "Devices/MOTOR/motor_headers.h"
#include <string.h>

extern const pid_struct_t fix_hip_pid_init_val;
extern const pid_struct_t wz_torque_Stool_pid_init_val;
extern const pid_struct_t tq_pid_init_val;
extern const pid_struct_t wz_torque_LegW_ang_pid_init_val;
extern const pid_struct_t wz_torque_LegW_omega_pid_init_val;
extern const pid_struct_t anti_split_pid_init_val;

extern const pid_struct_t roll_ang_pid_init_val;
extern const pid_struct_t roll_spd_pid_init_val;

extern const pid_struct_t leg_length_rpm_pid_init_val;
extern const pid_struct_t leg_length_ang_pid_init_val;

extern const pid_struct_t chassis_follow_pid_init_val;
extern const pid_struct_t chassis_vision_follow_pid_init_val;

extern const pid_struct_t yaw_pid_ang_loop;
extern const pid_struct_t yaw_pid_rpm_loop;
extern const pid_struct_t pitch_pid_ang_loop;
extern const pid_struct_t pitch_pid_rpm_loop;

extern const pid_struct_t yaw_imu_pid_ang_loop;
extern const pid_struct_t yaw_imu_pid_rpm_loop;
extern const pid_struct_t yaw_imu_pid_ang_vision_loop;
extern const pid_struct_t yaw_imu_pid_rpm_vision_loop;
extern const pid_struct_t pitch_imu_pid_ang_loop;
extern const pid_struct_t pitch_imu_pid_rpm_loop;

extern const pid_struct_t shoot_left_fric_pid_init_val;
extern const pid_struct_t shoot_right_fric_pid_init_val;
extern const pid_struct_t dial_rpm_pid_init_val;
extern const pid_struct_t dial_ang_pid_init_val;

extern const pid_struct_t self_power_base_ratio_pid_init_val;
extern const pid_struct_t self_power_limit_pid_init_val;
extern const pid_struct_t self_power_unlimit_pid_init_val;
extern const pid_struct_t power_limit_init_val;
extern const pid_struct_t power_unlimit_init_val;
extern const pid_struct_t power_buffer_r_contain_pid_init;
#define INIT_PID_STRUCT(p,c) memcpy(&(p),&(c),sizeof(pid_struct_t));
/*********************************************************************************/
extern const M_LPF_t pitch_lpf_init_val;
extern const M_LPF_t yaw_lpf_init_val;
extern const M_LPF_t R_fric_lpf_init_val;
extern const M_LPF_t L_fric_lpf_init_val;
extern const M_LPF_t dial_lpf_init_val;
extern const M_LPF_t R_wheel_lpf_init_val;
extern const M_LPF_t L_wheel_lpf_init_val;
extern const M_LPF_t LF_hip_lpf_init_val;
extern const M_LPF_t LB_hip_lpf_init_val;
extern const M_LPF_t RF_hip_lpf_init_val;
extern const M_LPF_t RB_hip_lpf_init_val;

#endif

