/**
 * @file rc.c
 *
 * @brief 遥控接收与解算

 *
 * @copyright SCNU-PIONEER (c) 2022-2023
 *
 */
#include "rc.h"

#include "base/drv_uart.h"
#include "drv_conf.h"


#include "Algorithm/referee_crc.h"

#include "app/behaviour.h"

#include <string.h>

int32_t frame_offset = 0;
int32_t receive_size = 0;

extern uint8_t rc_sc;

// 缓冲区设为两倍帧长，实现双缓冲接收
RAM_PERSIST uint8_t vt_rc_rx_lost = VT_RC_RX_MAX_LOST;
#if USE_VT_RC_UART == 1
uint8_t vt_rc_data_buffer[2 * VT_RC_FRAME_LEN];
int32_t vt_frame_offset = 0;
// RAM_PERSIST static uint8_t vt_rc_rx_lost = VT_RC_RX_MAX_LOST;
extern UART_HandleTypeDef VT_RC_UART_HANDLE;
#endif

RAM_PERSIST uint8_t dt7_rc_rx_lost = RC_RX_LOST_MAX;
#if USE_RC_UART == 1
RAM_PERSIST static rc_ctrl_t rc_ctrl_data;
RAM_PERSIST rc_ctrl_t vt_data;
RAM_PERSIST rc_ctrl_t dt7_data;
// RAM_PERSIST static uint8_t dt7_rc_rx_lost = RC_RX_LOST_MAX;

uint8_t rc_data_buffer[2 * RC_FRAME_LENGTH];
extern UART_HandleTypeDef RC_UART_HANDLE;

/**
 * @brief parse remote control data and store it
 * @param[in]  pData   pointer to data buffer
 * @return error code, err=0 no error, err!=0 with specific error
 * @attention  must ensure that the buffer len is larger than RC_FRAME_LENGTH
 */
uint8_t parse_rc_data(uint8_t *pData) {
  dt7_rc_rx_lost = 0;
  rc_ctrl_t _dt7_data = {0};
  _dt7_data.rc.ch0 =
      (int16_t)((int16_t)pData[0] | ((int16_t)pData[1] << 8)) & 0x07FF;
  if (_dt7_data.rc.ch0 > RC_CH_VALUE_MAX || _dt7_data.rc.ch0 < RC_CH_VALUE_MIN)
    return RC_CH_ERROR;
  _dt7_data.rc.ch0 -= RC_CH_VALUE_OFFSET;

  _dt7_data.rc.ch1 =
      (int16_t)(((int16_t)pData[1] >> 3) | ((int16_t)pData[2] << 5)) & 0x07FF;
  if (_dt7_data.rc.ch1 > RC_CH_VALUE_MAX || _dt7_data.rc.ch1 < RC_CH_VALUE_MIN)
    return RC_CH_ERROR;
  _dt7_data.rc.ch1 -= RC_CH_VALUE_OFFSET;

  _dt7_data.rc.ch2 =
      (int16_t)(((int16_t)pData[2] >> 6) | ((int16_t)pData[3] << 2) |
                ((int16_t)pData[4] << 10)) &
      0x07FF;
  if (_dt7_data.rc.ch2 > RC_CH_VALUE_MAX || _dt7_data.rc.ch2 < RC_CH_VALUE_MIN)
    return RC_CH_ERROR;
  _dt7_data.rc.ch2 -= RC_CH_VALUE_OFFSET;

  _dt7_data.rc.ch3 =
      (int16_t)(((int16_t)pData[4] >> 1) | ((int16_t)pData[5] << 7)) & 0x07FF;
  if (_dt7_data.rc.ch3 > RC_CH_VALUE_MAX || _dt7_data.rc.ch3 < RC_CH_VALUE_MIN)
    return RC_CH_ERROR;
  _dt7_data.rc.ch3 -= RC_CH_VALUE_OFFSET;

  _dt7_data.rc.switch_left = (uint8_t)((uint8_t)(pData[5] >> 4) & 0x0C) >> 2;
  _dt7_data.rc.switch_right = (uint8_t)((uint8_t)(pData[5] >> 4) & 0x03);

  _dt7_data.mouse.x = (int16_t)((int16_t)pData[6]) | ((int16_t)pData[7] << 8);
  _dt7_data.mouse.y = (int16_t)((int16_t)pData[8]) | ((int16_t)pData[9] << 8);
  _dt7_data.mouse.z = (int16_t)((int16_t)pData[10]) | ((int16_t)pData[11] << 8);

  _dt7_data.mouse.press_left = (uint8_t)pData[12];
  _dt7_data.mouse.press_right = (uint8_t)pData[13];

  _dt7_data.keyboard.keycode =
      (((uint16_t)pData[14]) | ((uint16_t)pData[15] << 8));

  _dt7_data.wheel = (int16_t)((int16_t)pData[16]) | ((int16_t)pData[17] << 8);

  memcpy(&dt7_data, &_dt7_data, sizeof(rc_ctrl_t));
  return RC_NO_ERROR;
}

/**
 * @brief      enable remote control uart it and initialize DMA
 * @return     set HAL_OK or HAL_BUSY
 */
HAL_StatusTypeDef rc_recv_dma_init(void) {
  // dt7_rc_rx_lost = RC_RX_LOST_MAX;
  memset(rc_data_buffer, 0, 2 * RC_FRAME_LENGTH);
  HAL_StatusTypeDef result = HAL_OK;
  result |= uart_recv_dma_H7multibuffer_init(
      &(RC_UART_HANDLE), (uint32_t *)&rc_data_buffer[0],
      (uint32_t *)&rc_data_buffer[RC_FRAME_LENGTH], 2 * RC_FRAME_LENGTH);
  return result;
}
#endif

#if USE_VT_RC_UART == 1

uint8_t parse_vt_rc_data(uint8_t *data_ptr) {
  vt_rc_rx_lost = 0;
  vt_rc_frame_t *frame = (vt_rc_frame_t *)data_ptr;
  rc_ctrl_t _vt_data = {0};
  if (frame->vt_rc_cmdid == VT_FRAME_CMDID &&
      Verify_CRC8_Check_Sum(data_ptr, sizeof(frame_header_t)) &&
      Verify_CRC16_Check_Sum(data_ptr, sizeof(vt_rc_frame_t))) {
    _vt_data.mouse.x = frame->data.mouse_x;
    _vt_data.mouse.y = frame->data.mouse_y;
    _vt_data.mouse.z = frame->data.mouse_z;
    _vt_data.mouse.press_left = frame->data.left_button_down;
    _vt_data.mouse.press_right = frame->data.right_button_down;
    _vt_data.keyboard.keycode = frame->data.keyboard_value;
    memcpy(&vt_data, &_vt_data, sizeof(rc_ctrl_t));
    return RC_NO_ERROR;
  } else
    return RC_VERIFY_ERR;
}

/**
 * @brief      enable vt remote control uart it and initialize DMA
 * @return     set HAL_OK or HAL_BUSY
 */
HAL_StatusTypeDef vt_rc_recv_dma_init(void) {
  dt7_rc_rx_lost = RC_RX_LOST_MAX;
  memset(&vt_data, 0, sizeof(rc_ctrl_t));
  HAL_StatusTypeDef result = HAL_UARTEx_ReceiveToIdle_DMA(
      &(VT_RC_UART_HANDLE), (uint8_t *)&vt_data, RC_FRAME_LENGTH * 2);
  return result;
}
#endif

#if USE_RC_UART == 1 || USE_VT_RC_UART == 1
/**
 * @brief uart idle interrupt routine implementation
 * @param[in]  huart   pointer to UART_HandleTypeDef
 * @return none
 */
void rc_uart_idle_handle(UART_HandleTypeDef *huart, uint16_t Size) {
#if USE_RC_UART == 1
  if (huart->Instance == RC_UART) {
    uint16_t size = huart->RxXferCount;
    if (((((DMA_Stream_TypeDef *)huart->hdmarx->Instance)->CR) & DMA_SxCR_CT) ==
        RESET) {
      __HAL_DMA_DISABLE(huart->hdmarx);
      ((DMA_Stream_TypeDef *)huart->hdmarx->Instance)->CR |= DMA_SxCR_CT;
      __HAL_DMA_SET_COUNTER(huart->hdmarx, 2 * RC_FRAME_LENGTH);
      if (size == RC_FRAME_LENGTH) {
        parse_rc_data(&rc_data_buffer[0]);
      }
    } else {
      __HAL_DMA_DISABLE(huart->hdmarx);
      ((DMA_Stream_TypeDef *)huart->hdmarx->Instance)->CR &= ~(DMA_SxCR_CT);
      __HAL_DMA_SET_COUNTER(huart->hdmarx, 2 * RC_FRAME_LENGTH);
      if (size == RC_FRAME_LENGTH) {
        parse_rc_data(&rc_data_buffer[RC_FRAME_LENGTH]);
      }
    }
    __HAL_DMA_ENABLE(huart->hdmarx);
    // uint16_t size = huart->RxXferCount;
    // if (size <= RC_FRAME_LENGTH) {
    //   parse_rc_data(rc_data_buffer);
    // }
    // rc_recv_dma_init(); // 接收完毕后重启
  }

#endif

#if USE_VT_RC_UART == 1
  if (huart->Instance == VT_RC_UART &&
      __HAL_UART_GET_FLAG(huart, UART_FLAG_IDLE)) {
    __HAL_UART_CLEAR_IDLEFLAG(huart);
    DMA_Stream_TypeDef *uhdma = huart->hdmarx->Instance;
    receive_size =
        (int32_t)(2 * VT_RC_FRAME_LEN - uhdma->NDTR) - vt_frame_offset;
    if (receive_size == VT_RC_FRAME_LEN || receive_size == -VT_RC_FRAME_LEN) {
      if (parse_vt_rc_data(&vt_rc_data_buffer[vt_frame_offset]) ==
          RC_NO_ERROR) {
        vt_rc_rx_lost = 0;
      } else
        vt_rc_rx_lost = VT_RC_RX_MAX_LOST;
      vt_frame_offset = (int32_t)(vt_frame_offset == 0) * VT_RC_FRAME_LEN;
    } else if (receive_size != 0) {
      // some bytes lost, reset DMA buffer
      __HAL_DMA_ENABLE(huart->hdmarx);
      CLEAR_BIT(huart->Instance->CR3, USART_CR3_DMAR);
      __HAL_DMA_DISABLE(huart->hdmarx);
      uhdma->NDTR = (uint32_t)(VT_RC_FRAME_LEN * 2);
      vt_frame_offset = 0;
      __HAL_DMA_CLEAR_FLAG(huart->hdmarx,
                           __HAL_DMA_GET_TC_FLAG_INDEX(huart->hdmarx));
      __HAL_DMA_CLEAR_FLAG(huart->hdmarx,
                           __HAL_DMA_GET_HT_FLAG_INDEX(huart->hdmarx));
      __HAL_DMA_CLEAR_FLAG(huart->hdmarx,
                           __HAL_DMA_GET_TE_FLAG_INDEX(huart->hdmarx));
      __HAL_DMA_ENABLE(huart->hdmarx);
      SET_BIT(huart->Instance->CR3, USART_CR3_DMAR);
    }
  }
#endif
}

#endif

/**
  * @brief  get the pointer of remote control data
  * @return pointer of rc_ctrl_t
  * @attention  to avoid unintended modification,
                                don't use get_rc_data_ptr
  */
rc_ctrl_t *get_rc_data_ptr(void) {
  if (rc_sc == VT_CONTROLLER)
    return &vt_data;
  else if (rc_sc == DT7_CONTROLLER)
    return &dt7_data;
  else
    return NULL;
}
/**
 * @brief get the pointer of DT7 control data
 */
rc_ctrl_t *get_dt7_data_ptr(void) { return &dt7_data; }
/**
 * @brief get the pointer of VT control data
 */
rc_ctrl_t *get_vt_data_ptr(void) { return &vt_data; }

/**
 * @brief  get a copy of remote control data
 * @return a copy of data in rc_ctrl_t
 */
rc_ctrl_t get_rc_data(void) {
  rc_ctrl_t tmp;
// 关闭中断防止复制数据时发生中断使数据无效
#if USE_RC_UART == 1
  __HAL_UART_DISABLE_IT(&(RC_UART_HANDLE), UART_IT_IDLE);
#endif
#if USE_VT_RC_UART == 1
  __HAL_UART_DISABLE_IT(&(VT_RC_UART_HANDLE), UART_IT_IDLE);
#endif
  tmp = rc_ctrl_data;
#if USE_VT_RC_UART == 1
  __HAL_UART_ENABLE_IT(&(VT_RC_UART_HANDLE), UART_IT_IDLE);
#endif
#if USE_RC_UART == 1
  __HAL_UART_ENABLE_IT(&(RC_UART_HANDLE), UART_IT_IDLE);
#endif
  return tmp;
}

/**
 * @brief  detect if one key is pressed
 * @return 0 for not pressed, others for pressed
 */
uint32_t is_key_pressed(uint16_t key) {
  robot_t *robot = get_robot_ptr();
  if (robot->rc_sc == DT7_CONTROLLER)
    return ((dt7_data.keyboard.keycode & key) == key);
  else if (robot->rc_sc == VT_CONTROLLER)
    return ((vt_data.keyboard.keycode & key) == key);
  else
    return 0;
}

/**
 * @brief  detect if one key is last pressed
 * @return 0 for not pressed, others for pressed
 */
uint32_t is_key_last_pressed(uint16_t key) {
  if (rc_sc == DT7_CONTROLLER)
    return ((dt7_data.keyboard.last_keycode & key) == key);
  else if (rc_sc == VT_CONTROLLER)
    return ((vt_data.keyboard.last_keycode & key) == key);
  else
    return 0;
}

/**
 * @brief  update last state of keyboard and mouse
 * @return none
 */
/*更新过去遥控输入状态状态*/
void update_rc_last_key(uint8_t rc_sc) {
  if (rc_sc == DT7_CONTROLLER) {
    dt7_data.keyboard.last_keycode = dt7_data.keyboard.keycode;
    dt7_data.mouse.last_press_left = dt7_data.mouse.press_left;
    dt7_data.mouse.last_press_right = dt7_data.mouse.press_right;
    dt7_data.rc.last_switch_left = dt7_data.rc.switch_left;
    dt7_data.rc.last_switch_right = dt7_data.rc.switch_right;
  }
  if (rc_sc == VT_CONTROLLER) {
    vt_data.keyboard.last_keycode = vt_data.keyboard.keycode;
    vt_data.mouse.last_press_left = vt_data.mouse.press_left;
    vt_data.mouse.last_press_right = vt_data.mouse.press_right;
    vt_data.rc.last_switch_left = vt_data.rc.switch_left;
    vt_data.rc.last_switch_right = vt_data.rc.switch_right;
  }
}

/**
 * @brief  check if remote control is offline
 * @return 0 for remote control online, others for offline
 */
uint32_t is_rc_offline(void) { return dt7_rc_rx_lost >= RC_RX_LOST_MAX; }

#if USE_VT_RC_UART == 1
/**
 * @brief  check if vt remote control is offline
 * @return 0 for remote control online, others for offline
 */
uint32_t is_vt_rc_offline(void) { return vt_rc_rx_lost >= VT_RC_RX_MAX_LOST; }

#endif

/**
 * @brief  increment of dt7_rc_rx_lost counter, should be call after process of
 * all rc data
 * @return none
 */
void inc_rc_rx_lost(void) {
  if (dt7_rc_rx_lost < RC_RX_LOST_MAX)
    dt7_rc_rx_lost++;
#if USE_VT_RC_UART == 1
  if (vt_rc_rx_lost < VT_RC_RX_MAX_LOST)
    vt_rc_rx_lost++;
#endif
}
