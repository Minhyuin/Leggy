#ifndef _CHASSIS_H
#define _CHASSIS_H

#include "base/rc.h"
#include "robot.h"

typedef struct {
  float v_x;
  float v_y;
  float w_z;
} chassis_state_t;

typedef enum { SPEED_BACK = 0, SPEED_FRONT, SPEED_NORMAL } accel_state_t;
extern accel_state_t accel_state;
extern float max_acc;

#define NORMAL_ACC 2.f
#define NORMAL_STOP_ACC 2.f
#define FLY_ACC 0.5f
#define NOR_SIDEWAYS_ACC NORMAL_ACC
#define BAL_SIDEWAYS_ACC 0.5f
#define CREEP_ACC 1.5f
#define RUSH_ACC 99999.0f

#define MAX_VX_SPEED 3.00f
#define MAX_VY_SPEED 3.00f

#define MAX_VX_TIRED_SPEED 0.5f
#define MAX_VY_TIRED_SPEED 0.5f

#define MAX_CREEP_SPEED 4.0f

#define TANK_SPIN_GAIN 0.00000050f

#define SPINNING_TEST_K 42
#define SPINNING_CYCLE_K 4.5f
#define SPINNING_BASE_K 8.0f
#define SPINNING_REDUCE_K 1.f
#define SPINNING_MOVE_GAIN 2.f

#define SPINNING_MOV_GAIN_FORy 0.02f
#define SPINNING_MOV_GAIN_FORx 0.02f

#define SPINNING_SHUT_DEADBAND 0.4599609375f

void chassis_init(void);
void chassis_ctrl_loop(float dt, robot_t *robot);
void chassis_state_clear(chassis_state_t *state);
float get_spinning_speed(robot_state_t *state);
uint8_t is_chassis_reseted(void);
uint8_t *get_chassis_reset_flag_ptr(void);

#endif
