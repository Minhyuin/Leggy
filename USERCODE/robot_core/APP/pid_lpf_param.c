#include "pid_lpf_param.h"
#include "drv_conf.h"
//pid digital difference
/*PID参数文件*/
#if ROBOT_TYPE == WHEELLEGGED_INFANTRY
//chassis pid
//------------------------------------------------------------------------------------------

/*Stool*/
const pid_struct_t wz_torque_Stool_pid_init_val={
	.kp = 0.5f,
	.ki = 0.0f,
	.kd = 0.001f,
	.i_max = 0,
	.out_max = 3.2f,
	.k_deadband = 0.0f,
	.deadband_zero_output = 0,
	.dt = 1.f/CHASSIS_TIM_FREQ,
};
const pid_struct_t fix_hip_pid_init_val={
    .kp = 0.0f,
	.ki = 0.0f,
	.kd = 0.0f,
	.i_max = 0,
	.out_max = 0,
	.k_deadband = 0.0f,
	.deadband_zero_output = 0,
	.dt = 1.f/CHASSIS_TIM_FREQ,
};
const pid_struct_t tq_pid_init_val={
    .kp = 60.0f,
    .ki = 2.0f,
    .kd = 2.0f,
    .i_max = 10.0f,
    .out_max = 40.0f,//40
	.k_deadband = 0.0f,
	.deadband_zero_output = 0,
	.dt = 1.f/CHASSIS_TIM_FREQ,
};

/*LegW*/
const pid_struct_t wz_torque_LegW_omega_pid_init_val={
	.kp = 2.0f,
	.ki = 0.0001f,
	.kd = 0.f,
	.i_max = 0.5f,
	.out_max = 3.f,
	.k_deadband = 0.0f,
	.deadband_zero_output = 0,
	.dt = 1.f/CHASSIS_TIM_FREQ,
}; // 转向环旧环
const pid_struct_t wz_torque_LegW_ang_pid_init_val={
	.kp = 0.350f,
	.ki = 0.0f,
	.kd = 0.f,
	.i_max = 0,
	.out_max = 1.5f,
	.k_deadband = 0.0f,
	.deadband_zero_output = 0.0f,
	.dt = 1.f/CHASSIS_TIM_FREQ,
}; // 转向环

const pid_struct_t anti_split_pid_init_val={
	.kp = 70.f,
    .ki = 0.2f,
    .kd = 0.5f,
    .i_max = 5,
    .out_max = 40,//20,
	.k_deadband = 0.0f,
	.deadband_zero_output = 0,
	.dt = 1.f/CHASSIS_TIM_FREQ,
};

const pid_struct_t leg_length_ang_pid_init_val={
	.kp = 5.0f,
	.ki = 1.0f,
	.kd = 0.025f,
	.i_max = 5,
	.out_max = 15,
	.k_deadband = 0.0f,
	.deadband_zero_output = 0,
	.dt = 1.f/CHASSIS_TIM_FREQ,
};
const pid_struct_t leg_length_rpm_pid_init_val={
	.kp = 80.f,//80.0f,
	.ki = 10.f,
	.kd = 0.0f,
	.i_max = 10,
	.out_max = 999,//120
	.k_deadband = 0.0f,
	.deadband_zero_output = 0,
	.dt = 1.f/CHASSIS_TIM_FREQ,
};

const pid_struct_t chassis_follow_pid_init_val={
	.kp = 5.0f,
	.ki = 0.5f,
	.kd = 0.0000f,
	.i_max = 1.1,
	.out_max = 5,
	.k_deadband = 0.01f,
	.deadband_zero_output = 1,
	.dt = 1.f/CHASSIS_TIM_FREQ,
};
const pid_struct_t chassis_vision_follow_pid_init_val = {
    .kp = 0.05f,
    .ki = 0.0f,
    .kd = 0.004f,
    .i_max = 10,
    .out_max = 150,
    .k_deadband = 20.0f,
    .deadband_zero_output = 1,
    .dt = 1.f / CHASSIS_TIM_FREQ,
};

const pid_struct_t roll_ang_pid_init_val = {
    .kp = 20.f,
    .ki = 100.0f,
    .kd = 0.0f,
    .i_max = 7.f,
    .out_max = 10.f,
    .k_deadband = 0.0f,
    .deadband_zero_output = 0,
    .dt = 1.f / CHASSIS_TIM_FREQ,
};

const pid_struct_t roll_spd_pid_init_val={
	.kp = 0.02f,
	.ki = 0.0f,
	.kd = 0.0f,
	.i_max = 0.3f,
	.out_max = 0.1f,
	.k_deadband = 0.0f,
	.deadband_zero_output = 0,
	.dt = 1.f/CHASSIS_TIM_FREQ,
};

//gimbal motor pid
//------------------------------------------------------------------------------------------

const pid_struct_t yaw_pid_ang_loop={
	.kp = 0.1f,
	.ki = 0.0f,
	.kd = 1.0f,
	.i_max = GM6020_VOLT_MAX,
	.out_max = GM6020_VOLT_DATA_MAX/10,
	.k_deadband = 0.0f,
	.dt = 1.f/CHASSIS_TIM_FREQ,
};
const pid_struct_t yaw_pid_rpm_loop={
	.kp = 0.9f,
	.ki = 0.00f,
	.kd = 0.0f,
	.i_max = GM6020_VOLT_MAX,
	.out_max = GM6020_VOLT_MAX,
	.k_deadband = 0.0f,
	.dt = 1.f/CHASSIS_TIM_FREQ,
};

const pid_struct_t pitch_pid_ang_loop={
	.kp = 0.12f,//0.22
	.ki = 0.00002f,  //0.002
	.kd = 1.0f,  //0.04
	.i_max = GM6020_VOLT_MAX,
	.out_max = GM6020_VOLT_DATA_MAX/10,
	.k_deadband = 0.0f,
	.dt = 1.f/CHASSIS_TIM_FREQ,
};
const pid_struct_t pitch_pid_rpm_loop={
	.kp = 1.5f, //200
	.ki = 0.0f,  //0.01
	.kd = 0.0f,
	.i_max = GM6020_VOLT_MAX,
	.out_max = GM6020_VOLT_MAX,
	.k_deadband = 0.0f,
	.dt = 1.f/CHASSIS_TIM_FREQ,
};

//gimbal imu pid
//------------------------------------------------------------------------------------------
const pid_struct_t yaw_imu_pid_ang_vision_loop={
	.kp = 0.3f, //1.0f,        
	.ki = 0.0f,       
	.kd = 0.0f, //15.0f,      
	.i_max = GM6020_VOLT_MAX,
	.out_max = GM6020_VOLT_DATA_MAX/10,
	.k_deadband = 0.0f,
	.dt = 1.f/GIMBAL_TIM_FREQ,
};
const pid_struct_t yaw_imu_pid_rpm_vision_loop={
	.kp = 1.f,   
	.ki = 0.0f,
	.kd = 0.0f,
	.i_max = GM6020_VOLT_MAX,
	.out_max = GM6020_VOLT_MAX,
	.k_deadband = 0.0f,
	.dt = 1.f/CHASSIS_TIM_FREQ,
};
const pid_struct_t yaw_imu_pid_ang_loop={
	.kp = 0.3f,         
	.ki = 0.f,       
	.kd = 0.f,       
	.i_max = GM6020_VOLT_MAX,
	.out_max = GM6020_VOLT_DATA_MAX/10,
	.k_deadband = 0.0f,
	.dt = 1.f/GIMBAL_TIM_FREQ,
};
const pid_struct_t yaw_imu_pid_rpm_loop={
	.kp = 1.f,   
	.ki = 0.f,
	.kd = 0.0f,
	.i_max = GM6020_VOLT_MAX,
	.out_max = GM6020_VOLT_MAX,
	.k_deadband = 0.0f,
	.dt = 1.f/GIMBAL_TIM_FREQ,
};

const pid_struct_t pitch_imu_pid_ang_loop={
	.kp = 0.6f,
	.ki = 0.0f,   
	.kd = 0.3f,
	.i_max = GM6020_VOLT_MAX,
	.out_max = GM6020_VOLT_DATA_MAX/10,
	.k_deadband = 0.0f,
	.dt = 1.f/GIMBAL_TIM_FREQ,
};
const pid_struct_t pitch_imu_pid_rpm_loop={
	.kp = 0.35f,
	.ki = 0.0f,
	.kd = 0.1f, 
	.i_max = GM6020_VOLT_MAX,
	.out_max = GM6020_VOLT_MAX,
	.k_deadband = 0.0f,
	.dt = 1.f/GIMBAL_TIM_FREQ,
};

//shoot pid
//------------------------------------------------------------------------------------------


const pid_struct_t shoot_left_fric_pid_init_val={
	.kp = 10.0f,//15.0f,
	.ki = 0.0f,
	.kd = 3.5f,//12.0f,   
	.i_max = C620_CURR_DATA_MAX/50,
	.out_max = C620_CURR_DATA_MAX,
	.k_deadband = 0.0f,
	.dt = 1.f/SHOOTER_TIM_FREQ,
};

const pid_struct_t shoot_right_fric_pid_init_val={
	.kp = 9.7f,//15.0f,
	.ki = 0.0f,//0.0f,
	.kd = 3.5f,//12.0f,   
	.i_max = C620_CURR_DATA_MAX/50,
	.out_max = C620_CURR_DATA_MAX,
	.k_deadband = 0.0f,
	.dt = 1.f/SHOOTER_TIM_FREQ,
};

const pid_struct_t dial_rpm_pid_init_val={
	.kp = 0.007f,
	.ki = 0.0f,
	.kd = 0.0005f,
	.i_max = 0.018f,
	.out_max = Kn_M2006 * C610_CURR_MAX,
	.k_deadband = 0.0f,
	.dt = 1.f/SHOOTER_TIM_FREQ,
};

const pid_struct_t dial_ang_pid_init_val={
	.kp = 5.00f,
	.ki = 0.000001f,
	.kd = 33.0f,
	.i_max = 0.018f,
	.out_max = Kn_M2006 * C610_CURR_MAX,
	.k_deadband = 0.0f,
	.dt = 1.f/SHOOTER_TIM_FREQ,
};


//power limit pid
//------------------------------------------------------------------------------------------

const pid_struct_t self_power_base_ratio_pid_init_val ={
	.kp = 0.008f,
	.ki = 0.001f,
	.kd = 0.f,
	.i_max = 1.f,
	.out_max = 1.f,
	.k_deadband = 0.0f,
	.dt = 1.f/CHASSIS_TIM_FREQ,
};

const pid_struct_t self_power_limit_pid_init_val ={
	.kp = 0.06f,
	.ki = 2.f,
	.kd = 0.0f,
	.i_max = 0.1f,
	.out_max = 1.f,
	.k_deadband = 0.0f,
	.dt = 1.f/CHASSIS_TIM_FREQ,
};

const pid_struct_t self_power_unlimit_pid_init_val ={
	.kp = 0.06f,
	.ki = 2.f,
	.kd = 0.0f,
	.i_max = 0.1f,
	.out_max = 1.f,
	.k_deadband = 0.0f,
	.dt = 1.f/CHASSIS_TIM_FREQ,
};

const pid_struct_t power_limit_init_val ={
	.kp = 0.002f,
	.ki = 9.99999975e-06f,
	.kd = 0.0f,
	.i_max = 0.1f,
	.out_max = 1.f,
	.k_deadband = 0.0f,
	.dt = 1.f/CHASSIS_TIM_FREQ,
};

const pid_struct_t power_unlimit_init_val ={
	.kp = 0.0015f,
	.ki = 2.f,
	.kd = 0.00001f,
	.i_max = 0.1f,
	.out_max = 1.f,
	.k_deadband = 0.0f,
	.dt = 1.f/CHASSIS_TIM_FREQ,
};


const pid_struct_t power_buffer_r_contain_pid_init ={
	.kp = 0.001f,
	.ki = 0.0f,
	.kd = 0.0f,
	.i_max = 5,
	.out_max = 50,
	.k_deadband = 0.0f,
	.dt = 1.f/CHASSIS_TIM_FREQ,
};
/*********************************************************************************/
// GIMBAL_TIM_FREQ SHOOTER_TIM_FREQ CHASSIS_TIM_FREQ来自配置文件drv_conf 需要手动配置
// 根据电机调整
const M_LPF_t pitch_lpf_init_val ={
    .fc = 0.00001f,
    .ts = GIMBAL_TIM_FREQ
};
const M_LPF_t yaw_lpf_init_val ={
    .fc = 0.00001f,
    .ts = GIMBAL_TIM_FREQ
};
const M_LPF_t R_fric_lpf_init_val ={
    .fc = SHOOTER_TIM_FREQ / 2.56f,
    .ts = SHOOTER_TIM_FREQ
};
const M_LPF_t L_fric_lpf_init_val ={
    .fc = SHOOTER_TIM_FREQ / 2.56f,
    .ts = SHOOTER_TIM_FREQ
};
const M_LPF_t dial_lpf_init_val ={
    .fc = SHOOTER_TIM_FREQ / 2.56f,
    .ts = SHOOTER_TIM_FREQ
};
const M_LPF_t R_wheel_lpf_init_val={
    .fc = CHASSIS_TIM_FREQ / 2.56f,
    .ts = CHASSIS_TIM_FREQ
};
const M_LPF_t L_wheel_lpf_init_val={
    .fc = CHASSIS_TIM_FREQ / 2.56f,
    .ts = CHASSIS_TIM_FREQ
};
const M_LPF_t LF_hip_lpf_init_val={
    .fc = CHASSIS_TIM_FREQ / 2.56f,
    .ts = CHASSIS_TIM_FREQ
};
const M_LPF_t LB_hip_lpf_init_val={
    .fc = CHASSIS_TIM_FREQ / 2.56f,
    .ts = CHASSIS_TIM_FREQ
};
const M_LPF_t RF_hip_lpf_init_val={
    .fc = CHASSIS_TIM_FREQ / 2.56f,
    .ts = CHASSIS_TIM_FREQ
};
const M_LPF_t RB_hip_lpf_init_val={
    .fc = CHASSIS_TIM_FREQ / 2.56f,
    .ts = CHASSIS_TIM_FREQ
};
#endif
