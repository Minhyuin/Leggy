/**
 * @file test.c
 *
 * @brief 测试电机的抽象机构

 *
 * @copyright SCNU-PIONEER (c) 2024-2025
 *
 */
#include "test.h"

#include "Devices/MOTOR/motor_headers.h"
#include "base/power_ctrl.h"
#include "base/referee.h"
#include "drv_conf.h"


#include "algorithm/filter.h"
#include "algorithm/imu_fusion.h"
#include "algorithm/util.h"

#include "app/behaviour.h"
#include "app/bus_detect.h"
#include "app/gimbal.h"
#include "app/pid_lpf_param.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

extern FDCAN_HandleTypeDef hfdcan1;
extern FDCAN_HandleTypeDef hfdcan2;

const pid_struct_t test_motor_pid_init_value = {.kp = 0.0f,
                                                .ki = 0.0f,
                                                .kd = 0.0f,
                                                .i_max =
                                                    C620_CURR_DATA_MAX / 50,
                                                .out_max = C620_CURR_DATA_MAX,
                                                .k_deadband = 500};
pid_struct_t test_motor_pid;

float motor_output = 0;

void motor_test_init(void) {
#if USE_TEST_FILE
  motors_t *motors = get_motors_ptr();
  memcpy(&test_motor_pid, &test_motor_pid_init_value, sizeof(pid_struct_t));
  //  CAN1
  //  ID  rxId    txId
  //  1   0x20B   0x301
  DM_motor_init(&motors->test, motor_model_DM_DM8009, &TEST_MOTORS_HCAN, 1,
                RR_DM8009, &LF_hip_lpf_init_val);
  fdcan_user_init(&TEST_MOTORS_HCAN,
                  (uint32_t[]){rx_stdid_of(motors->LF_hip), 0}, 0);

#endif
  ;
}
HAL_StatusTypeDef motor_test_loop(float dt, robot_t *robot) {
#if USE_TEST_FILE
  motors_t *motors = get_motors_ptr();
  if (robot->robot_control_flag == DISABLE)
    motor_output = 0;
  else
    motor_output = 0.5f;
  LOAD_MOTOR_TFF(motors->test, motor_output);
  motors->test.AUX.EN = true;
  return set_all_motor_output(TEST_MOTORS);
#endif
  return HAL_OK;
}
