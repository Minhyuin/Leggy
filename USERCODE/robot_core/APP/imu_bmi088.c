#include "imu_bmi088.h"
#include "base/bsp_dwt.h"
#include "algorithm/imu_dcm.h"
#include "algorithm/imu_fusion.h"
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
// 计时变量
uint32_t INS_DWT_Count = 0;
float ins_dt = 0.0f;

dcm_init_t init_para = {
	.state = NULL,
	.covariance = NULL,
	.init_dcm_variance = DEFAULT_Q_DCM2_INIT,
	.init_bias_variance = DEFAULT_Q_GYRO_BIAS2_INIT};
uint8_t imu_start_error_cnt = 0;
void imu_init(void)
{ 
    bmi08x_delay_us(50*1000,0);
    while (INS_Init(1.f/IMU_TIM_FREQ) != BMI088_NO_ERROR){
        imu_start_error_cnt++;
        if(imu_start_error_cnt > 5){
            // imu init faile, reset all
            // __set_FAULTMASK(1);
            // NVIC_SystemReset();
        }
    }
    imu_start_error_cnt = 0;
    init_imu_dcm(&init_para);
}

void imu_update(imu_data_raw_t *raw, imu_data_fp_t *fp, eular_t *eular, float *tempture)
{
	ins_dt = DWT_GetDeltaT(&INS_DWT_Count);
    if(ins_dt == 0) ins_dt = 1.f/IMU_TIM_FREQ;
	INS_t *pINS = INS_update(ins_dt);
    raw->ax = pINS->Accel[0], raw->ay = pINS->Accel[1], raw->az = pINS->Accel[2];
    raw->gx = pINS->Gyro[0], raw->gy = pINS->Gyro[1], raw->gz = pINS->Gyro[2];
    fp->ax = pINS->MotionAccel_b[0], fp->ay = pINS->MotionAccel_b[1], fp->az = pINS->MotionAccel_b[2];
    fp->gx = pINS->MotionGyro_b[0], fp->gy = pINS->MotionGyro_b[1], fp->gz = pINS->MotionGyro_b[2];
    eular->pitch = pINS->Pitch, eular->roll = pINS->Roll, eular->yaw = pINS->Yaw;
    *tempture = BMI088.Temperature;
    bmi08x_delay_us(1000,0);
} 

#define SYNC_ACCEL_RDY 0
#define MAX_DELTA_TICK (25600 / 50)
/**
 * @brief   加速度偏置,由给上位机发送IMU原始数据+十二面矫正法得到数据
 *          详见 @ref 链接
 * @note[1] 标定过程中往上位机发的包是从bmi088那读到的原始数据,
 *          跟代码里的的矫正结构体acc_cali无关
 * @note[2] 发上上位机的imu_data_raw_t数据需要初始化a_fullscale与g_fullscale!!!
 *          否则上位机数据将为全0
 * @ref     https://scnu-pioneer.coding.net/p/ec/wiki/1511
 *
 */
static imu_acc_cal_t acc_cali = {
    .accel_T =
        {
            {1.008822f, 0.018558f, -0.017457f},
            {-0.019023f, 1.007048f, -0.008507f},
            {-0.007729f, 0.004648f, 1.009385f},
        },
    .accel_offs = {-57.968262f, -77.665039f, 87.129883f},
//     .accel_T = {
//         {2.006262 ,0.038242 ,-0.046433},
//  		{-0.013175 ,2.009372 ,-0.013777},
//  		{0.037494 ,-0.000290 ,2.016485}
//         },
//    .accel_offs = {-64.537842 ,-30.358887 ,-8.071045}

};
imu_gyro_cal_t gyro_cali = {
    .gx_bias = 0.575888872f, .gy_bias = -0.160271272f, .gz_bias = -0.266625613f,
    // set tco k=0 to disable tempture compensate
    //	.gx_tco_k = 0.14753359f,
    //	.gy_tco_k = -0.27116829f,
    //	.gz_tco_k = -0.26021563f,
    //
    //	.gx_tco_b0 = -10.01137403f,
    //	.gy_tco_b0 = -3.91955357f,
    //	.gz_tco_b0 = 11.72579286f,
};

void imu_kalman_update(imu_data_raw_t *raw, imu_data_fp_t *fp, eular_t *eular, float *tempture){
    ins_dt = DWT_GetDeltaT(&INS_DWT_Count);
    if(ins_dt == 0) ins_dt = 1.f/IMU_TIM_FREQ;
    BMI088_Read(&BMI088); // 读取传感器数据
    raw->a_fullscale = (float)ACCEL_RANGE_G * 9.7833f;
	raw->g_fullscale = (float)GYRO_RANGE_DPS * PI / 180.0f;
    // 轮腿欧拉角规定 抬头pitch减小	顺时针yaw减小	车头向前顺时针roll增大
    raw->ax = -BMI088.RawAccel[X_axis], raw->ay = -BMI088.RawAccel[Y_axis], raw->az = BMI088.RawAccel[Z_axis];
    raw->gx = -BMI088.RawGyro[X_axis], raw->gy = -BMI088.RawGyro[Y_axis], raw->gz = BMI088.RawGyro[Z_axis];
    *tempture = BMI088.Temperature;
    *fp = imu_correct(raw, &acc_cali, &gyro_cali,*tempture);
    imu_dcm_update(fp, &gyro_cali, ins_dt);
    imu_dcm_get_eular(eular);
    // bmi08x_delay_us(10,0);
}

