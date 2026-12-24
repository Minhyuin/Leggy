#include "drv_conf.h"
#include "INS_bmi088.h"
#include "algorithm/QuaternionEKF.h"
#include "algorithm/imu_mahony.h"
#include "base/bsp_dwt.h"
#include "spi.h"

#ifndef X_axis
    #define X_axis 0
#endif // !X_axis
#ifndef Y_axis
    #define Y_axis 1
#endif // !Y_axis
#ifndef Z_axis
    #define Z_axis 2
#endif // !Z_axis
#ifndef GRAVITY_G0
    #define GRAVITY_G0 9.7833f
#endif // !GRAVITY_G0
#ifndef IMU_TIM_FREQ
    #define IMU_TIM_FREQ 1000.f
#endif

INS_t INS;

struct MAHONY_FILTER_t mahony;
Axis3f Gyro,Accel;
float gravity[3] = {0, 0, };

float ins_time;
int stop_time;
float mahony_Kd = 0.2f;
float mahony_Ki = 0.f;
uint8_t INS_Init(float dt)
{ 
    uint8_t rslt = BMI088_init(&hspi2, 0); // 第二个参数置一进行标定
    // Kp 直接修正角速度 使其更接近真实值
    // Ki 减少系统累积漂移 保持姿态长时间稳定
    mahony_init(&mahony,mahony_Kd,mahony_Ki,dt);
    INS.AccelLPF = 0.0089f;
    INS.GyroLPF = 0.0189f;
    return rslt;
}

INS_t *INS_update(float dt)
{
	mahony.dt = dt;

    BMI088_Read(&BMI088);
    // 轮腿欧拉角规定 抬头pitch减小	顺时针yaw减小	车头向前顺时针roll增大
    INS.Accel[X_axis] = BMI088.Accel[Y_axis];
    INS.Accel[Y_axis] = -BMI088.Accel[X_axis];
    INS.Accel[Z_axis] = BMI088.Accel[Z_axis];
    Gyro.x = INS.Gyro[X_axis] = BMI088.Gyro[Y_axis];
    Gyro.y = INS.Gyro[Y_axis] = -BMI088.Gyro[X_axis];
    Gyro.z = INS.Gyro[Z_axis] = BMI088.Gyro[Z_axis];

    INS.temperature = BMI088.Temperature;

    // 对位置偏移进行加速度修正
    // 位置偏移加速度和离心加速度都为伪加速度 需要被减去
    Accel.x = INS.Accel[X_axis] = INS.Accel[X_axis] - (INS.Gyro[Y_axis]*INS.Gyro[Z_axis]*IMU_OFFSET_Y - INS.Gyro[Z_axis]*INS.Gyro[Z_axis]*IMU_OFFSET_X);
    Accel.y = INS.Accel[Y_axis] = INS.Accel[Y_axis] - (INS.Gyro[Z_axis]*INS.Gyro[X_axis]*IMU_OFFSET_X - INS.Gyro[X_axis]*INS.Gyro[Z_axis]*IMU_OFFSET_Y);
    Accel.z = INS.Accel[Z_axis] = BMI088.Accel[Z_axis];

    mahony_input(&mahony,Gyro,Accel);
    mahony_update(&mahony);
    mahony_output(&mahony);
    RotationMatrix_update(&mahony);
				
    INS.q[0]=mahony.q0;
    INS.q[1]=mahony.q1;
    INS.q[2]=mahony.q2;
    INS.q[3]=mahony.q3;
    
    // 将重力从导航坐标系n转换到机体系b,随后根据加速度计数据计算运动加速度
    float gravity_b[3];
    EarthFrameToBodyFrame(gravity, gravity_b, INS.q);
    for (uint8_t i = 0; i < 3; i++) {
      // 过低通滤波
      INS.MotionAccel_b[i] = (INS.Accel[i] - gravity_b[i]) * dt / (INS.AccelLPF + dt) 
														+ INS.MotionAccel_b[i] * INS.AccelLPF / (INS.AccelLPF + dt); 			
      INS.MotionGyro_b[i] = (INS.Gyro[i]) * dt / (INS.GyroLPF + dt) 
														+ INS.MotionGyro_b[i] * INS.GyroLPF / (INS.GyroLPF + dt); 
    }
    BodyFrameToEarthFrame(INS.MotionAccel_b, INS.MotionAccel_n, INS.q); // 转换回导航系n
    BodyFrameToEarthFrame(INS.MotionGyro_b, INS.MotionGyro_n, INS.q); // 转换回导航系n
    
    //死区处理
    if(fabsf(INS.MotionAccel_n[0])<0.02f){
        INS.MotionAccel_n[0]=0.0f;	//x轴
    }
    if(fabsf(INS.MotionAccel_n[1])<0.02f){
        INS.MotionAccel_n[1]=0.0f;	//y轴
    }
    if(fabsf(INS.MotionAccel_n[2])<0.04f){
        INS.MotionAccel_n[2]=0.0f;//z轴
    }
    
    if(ins_time>3000.0f)
    {
        INS.ins_flag=1;//四元数基本收敛，加速度也基本收敛，可以开始底盘任务
        // 获取最终数据
        INS.Pitch=mahony.roll;
        INS.Roll=mahony.pitch;
        INS.Yaw=mahony.yaw;
    
    //INS.YawTotalAngle=INS.YawTotalAngle+INS.Gyro[2]*0.001f;
        
        if (INS.Yaw - INS.YawAngleLast > 3.1415926f)
        {
                INS.YawRoundCount--;
        }
        else if (INS.Yaw - INS.YawAngleLast < -3.1415926f)
        {
                INS.YawRoundCount++;
        }
        INS.YawTotalAngle = 6.283f* INS.YawRoundCount + INS.Yaw;
        INS.YawAngleLast = INS.Yaw;
    }
    else
    {
        ins_time++;
    }
		return &INS;
} 

INS_t *get_ins_ptr(void){
    return &INS;
}

/**
 * @brief          Transform 3dvector from BodyFrame to EarthFrame
 * @param[1]       vector in BodyFrame
 * @param[2]       vector in EarthFrame
 * @param[3]       quaternion
 */
void BodyFrameToEarthFrame(const float *vecBF, float *vecEF, float *q)
{
    vecEF[0] = 2.0f * ((0.5f - q[2] * q[2] - q[3] * q[3]) * vecBF[0] +
                       (q[1] * q[2] - q[0] * q[3]) * vecBF[1] +
                       (q[1] * q[3] + q[0] * q[2]) * vecBF[2]);

    vecEF[1] = 2.0f * ((q[1] * q[2] + q[0] * q[3]) * vecBF[0] +
                       (0.5f - q[1] * q[1] - q[3] * q[3]) * vecBF[1] +
                       (q[2] * q[3] - q[0] * q[1]) * vecBF[2]);

    vecEF[2] = 2.0f * ((q[1] * q[3] - q[0] * q[2]) * vecBF[0] +
                       (q[2] * q[3] + q[0] * q[1]) * vecBF[1] +
                       (0.5f - q[1] * q[1] - q[2] * q[2]) * vecBF[2]);
}

/**
 * @brief          Transform 3dvector from EarthFrame to BodyFrame
 * @param[1]       vector in EarthFrame
 * @param[2]       vector in BodyFrame
 * @param[3]       quaternion
 */
void EarthFrameToBodyFrame(const float *vecEF, float *vecBF, float *q)
{
    vecBF[0] = 2.0f * ((0.5f - q[2] * q[2] - q[3] * q[3]) * vecEF[0] +
                       (q[1] * q[2] + q[0] * q[3]) * vecEF[1] +
                       (q[1] * q[3] - q[0] * q[2]) * vecEF[2]);

    vecBF[1] = 2.0f * ((q[1] * q[2] - q[0] * q[3]) * vecEF[0] +
                       (0.5f - q[1] * q[1] - q[3] * q[3]) * vecEF[1] +
                       (q[2] * q[3] + q[0] * q[1]) * vecEF[2]);

    vecBF[2] = 2.0f * ((q[1] * q[3] + q[0] * q[2]) * vecEF[0] +
                       (q[2] * q[3] - q[0] * q[1]) * vecEF[1] +
                       (0.5f - q[1] * q[1] - q[2] * q[2]) * vecEF[2]);
}




