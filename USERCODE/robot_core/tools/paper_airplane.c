#include "paper_airplane.h"
#include "tools/log.h"
#include "app/robot.h"
#include "stdarg.h"
#include "string.h"
#include <stdio.h>

LPF_t axpTw_fltr = {.fc = 1e2, .ts = 1.f / TIM7_IT_FREQ};
struct ddx_t {
  float last_val;
  uint32_t last_tick;
  LPF_t F;
} d2x = {.F = {.ts = 1.f / TIM7_IT_FREQ, .fc = 1e2}};

static float get_(struct ddx_t *ddX, float new) {
  uint32_t curr_tick = HAL_GetTick();
  LPF_update(&ddX->F,
             ((new - ddX->last_val) / (curr_tick - ddX->last_tick) * 1000.f));
  ddX->last_val = new;
  ddX->last_tick = curr_tick;
  return ddX->F.fltr_val;
}

float k_g = 0.9f, ax_offset = -0.3f;
/**
 * @brief 用户添加发送数据的函数,在里边调用pap_plot即可实现指定窗口显示数据
 */
void user_plot(void) {

  leg_state_t *leg_real = get_leg_real();
  leg_ctrl_t *leg_expt = get_leg_expt();
  motors_t *motor = get_motor_data_ptr();

  imu_t *imu = get_imu_data();

  // 添加要显示的数据
  pap_plot("imu", 3, imu->roll, imu->pitch, imu->yaw);

  pap_plot("motor_state", 2,           //
           motor->L_wheel.output,      //
           motor->L_wheel.real.current //
  );

  float Tlw = motor->L_wheel.real.torque, Trw = motor->R_wheel.real.torque;
  float _ax = (imu->ax - ax_offset) * cosf(imu->pitch) +
              k_g * (9.80665f) * sin(imu->pitch);
  LPF_update(&axpTw_fltr, DIV2(_ax, (Tlw - Trw) / 2, 1e2f));
  pap_plot("fltr_m", 1, axpTw_fltr.fltr_val);

  extern dual_vec_kf_t spd_alpha_fltr;
  float real_dx =
      (motor->L_wheel.real.omega - motor->R_wheel.real.omega) / 2 * D_WHEEL / 2;
  pap_plot("kalman_fltd_v", 2, spd_alpha_fltr.X._1, real_dx);
  pap_plot("kalman_fltd_a", 2, spd_alpha_fltr.X._2, get_(&d2x, real_dx));
  pap_plot("ax", 2, _ax, get_(&d2x, real_dx));
}

/*-----------------------驱动层----------------------------*/
#define buf_len (uint16_t)(0x400 - 1) // 缓冲区长度
// 太短会因为缓冲区溢出导致数据无法发出,可根据PAP_INFO.max_tx_data_len来确定
#define PLOTTER_FORMAT "%.5f"

/// @brief 纸飞机调试信息
struct {
  struct {
    uint32_t TX_cnt;
  } AUX;
  bool BUFFER_EN_FLAG; // 置为true时,将不再处理buffer内的数据
  float MAX_TX_FREQ;   // 取决于发送波特率
  float MIN_TX_TICK;   // 取决于发送波特率
  float REAL_TX_FREQ;  //
  uint32_t BOOM_CNT;   // 爆缓冲区长度的次数
  uint32_t max_tx_data_len;
} PAP_INFO = {.BUFFER_EN_FLAG = true};

uint16_t pap_tx_data_len = 0;
static char buffer[buf_len + 0x100] = {0};

void append_to_buffer(const char *fmt, ...) {
  // 避免跨数组赋值
  if (pap_tx_data_len > buf_len) {
    return;
  }
  // 存入数据
  va_list args;
  va_start(args, fmt);
  uint16_t len = vsnprintf(&buffer[pap_tx_data_len],
                           (int)(sizeof(buffer) - pap_tx_data_len), fmt, args);
  va_end(args);
  pap_tx_data_len += len;
}

/**
 * @brief 将一组需要绘制的曲线添加到缓冲区
 * @param prefix 窗口标识前缀,为字符串
 * @param num_args 当前窗口内跟随显示曲线的数据个
 *                 注意此项最多为16(软件最多显示16条线)
 * @param ... 具体数据
 * @bug   此处并没有对是否会可能的爆缓冲区做处理,暂时搁置
 */
void _pap_plot(const char *prefix, uint8_t num_args, ...) {
  // 避免超数量导致上位机异常
  if (num_args > 16)
    return;

  // 传入数据
  va_list args;
  va_start(args, num_args);
  // 添加前缀
  append_to_buffer("{%s}", prefix);
  // 添加数据
  for (uint8_t i = 0; i < num_args; ++i) {
    float data = va_arg(args, double);
    append_to_buffer(PLOTTER_FORMAT, data);
    if (i < num_args - 1) {
      append_to_buffer(",");
    }
  }
  // 添加换行符
  append_to_buffer("\n");
  va_end(args);
}

/**
 * @brief 将一组需要绘制的文本添加到缓冲区
 * @param prefix 窗口标识前缀,为字符串
 * @param string 显示的文本
 */
void _pap_text(const char *prefix, const char *string) {
  // 添加前缀和值
  append_to_buffer("{%s}%s\n", prefix, string);
}

static uint32_t pap_ts = 0;
bool is_pap_free(void) {
  return (host_uart.gState == HAL_UART_STATE_READY) &&
         // (HAL_DMA_GetState(host_uart.hdmatx) == HAL_DMA_STATE_READY) &&
         (HAL_GetTick() - pap_ts > PAP_INFO.MIN_TX_TICK);
}
void force_clear_pap_buffer(void) {
  memset(&buffer, 0, sizeof(buffer));
  pap_tx_data_len = 0;
  PAP_INFO.BUFFER_EN_FLAG = true;
}

/**
 * @brief 处理数据并发送到上位机paper_airplane
 * @note 该函数调用频率不能过低,否则会因为缓冲区塞爆导致丢帧
 */
void show_data_to_pap(void) {
  if (PAP_INFO.BUFFER_EN_FLAG == false) {
    pap_tx_data_len = 0; // 重新初始化,则将指针打回最开始
    PAP_INFO.BUFFER_EN_FLAG = true; // 自锁
  }
  // 未完成发送前,缓冲区是一直在接收来自别的线程的数据

  if (is_pap_free() == true) {
    // user_plot();

    //  炸缓冲区处理
    PAP_INFO.BUFFER_EN_FLAG = false; // 准备发送,那就不允许再往缓冲区里塞东西了
    if (pap_tx_data_len > PAP_INFO.max_tx_data_len)
      PAP_INFO.max_tx_data_len = pap_tx_data_len;
    if (pap_tx_data_len > sizeof(buffer)) {
      PAP_INFO.BOOM_CNT++; // 炸咯
      // return;
    }

    // 发送
    if (HAL_GPIO_ReadPin(USER_KEY_GPIO_Port, USER_KEY_Pin) == GPIO_PIN_SET) {
      // 摁下用户按键后,将不再调用FLASH,避免USB访问FLASH被占用
      // log_print((uint8_t *)buffer, pap_tx_data_len);
    }
    HAL_UART_Transmit(&host_uart, (uint8_t *)buffer, pap_tx_data_len, 0xffff);
    // HAL_UART_Transmit_DMA(&host_uart, (uint8_t *)buffer, 10);

    //  统计发送频率
    pap_ts = HAL_GetTick();
    static uint32_t _1S_tickstart = 0;
    PAP_INFO.AUX.TX_cnt++;
    if (HAL_GetTick() - _1S_tickstart > 1000) {
      _1S_tickstart = HAL_GetTick();
      PAP_INFO.REAL_TX_FREQ = PAP_INFO.AUX.TX_cnt;
      PAP_INFO.AUX.TX_cnt = 0;
    }

    // 固定起始位1位,数据位8位,无校验位,停止位1位,并带(pap_tx_data_len)个字节
    PAP_INFO.MIN_TX_TICK =
        1000.f * pap_tx_data_len * (1 + 8 + 0 + 1) / host_uart.Init.BaudRate;
    PAP_INFO.MAX_TX_FREQ = 1000.f / PAP_INFO.MIN_TX_TICK;
  }
}
