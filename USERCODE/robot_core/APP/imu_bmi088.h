#ifndef __IMU_BMI088_H
#define __IMU_BMI088_H

#include "algorithm/imu_fusion.h"
#include "base/INS_bmi088.h"
#include "drv_conf.h"
#include <stdint.h>

#define ACCEL_RANGE_G 6
#define GYRO_RANGE_DPS 2000

void imu_init(void);
void imu_update(imu_data_raw_t *raw, imu_data_fp_t *fp, eular_t *eular,
                float *tempture);
void imu_kalman_update(imu_data_raw_t *raw, imu_data_fp_t *fp, eular_t *eular,
                       float *tempture);
#endif
