#ifndef __INS_TASK_H
#define __INS_TASK_H

#include "Devices/BMI088/drv_bmi088.h"
#include "algorithm/QuaternionEKF.h"
#include "stdint.h"


#define INS_TASK_PERIOD 1
typedef struct {
  float q[4]; // 四元数估计值

  float Gyro[3];  // 机体系原始角速度
  float Accel[3]; // 机体系原始加速度

  float MotionGyro_b[3]; // 机体坐标滤波后角速度
  float MotionGyro_n[3]; // 绝对系角速度

  float MotionAccel_b[3]; // 机体坐标滤波后加速度
  float MotionAccel_n[3]; // 绝对系加速度

  float AccelLPF; // 加速度低通滤波系数
  float GyroLPF;  // 角速度低通滤波系数

  // 加速度在绝对系的向量表示
  float xn[3];
  float yn[3];
  float zn[3];

  float atanxz;
  float atanyz;

  // 位姿
  float Roll;
  float Pitch;
  float Yaw;
  float YawTotalAngle;
  float YawAngleLast;
  float YawRoundCount;

  float v_n; // 绝对系沿着水平运动方向的速度
  float x_n; // 绝对系沿着水平运动方向的位移

  float temperature;

  uint8_t ins_flag;
} INS_t;

/**
 * @brief 用于修正安装误差的参数,demo中可无视
 *
 */
typedef struct {
  uint8_t flag;

  float scale[3];

  float Yaw;
  float Pitch;
  float Roll;
} IMU_Param_t;

INS_t *get_ins_ptr(void);

extern uint8_t INS_Init(float dt);
extern INS_t *INS_update(float dt);

void BodyFrameToEarthFrame(const float *vecBF, float *vecEF, float *q);
void EarthFrameToBodyFrame(const float *vecEF, float *vecBF, float *q);

#endif
