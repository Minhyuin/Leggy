#include "drv_uart.h"

#include "ext_imu.h"

#define RX_DR_REG(huart) ((huart)->Instance->RDR)
// https://zhuanlan.zhihu.com/p/720966722
// tips: H7的串口设置不要把overrun和idle事件混用，否则会导致数据丢失 反正默认别勾上overrun就行了 
HAL_StatusTypeDef uart_recv_dma_H7multibuffer_init(UART_HandleTypeDef *huart, uint32_t *DstAddress, uint32_t *SecondMemAddress, uint32_t DataLength)
{
 huart->ReceptionType = HAL_UART_RECEPTION_TOIDLE; 
 huart->RxEventType = HAL_UART_RXEVENT_IDLE; 
 huart->RxXferSize = DataLength; 
 SET_BIT(huart->Instance->CR3,USART_CR3_DMAR); 
 __HAL_UART_ENABLE_IT(huart, UART_IT_IDLE);  
 return HAL_DMAEx_MultiBufferStart(huart->hdmarx,(uint32_t)&huart->Instance->RDR,(uint32_t)DstAddress,(uint32_t)SecondMemAddress,DataLength); 	
}
/*串口初始化DMA缓冲区函数*/
HAL_StatusTypeDef uart_recv_dma_init(UART_HandleTypeDef *huart,
                                     uint8_t *rx_buffer, uint16_t len) {
  HAL_UART_StateTypeDef state = huart->RxState;
  if (state == HAL_UART_STATE_READY) {
    __HAL_LOCK(huart);
    huart->pRxBuffPtr = (uint8_t *)rx_buffer;
    huart->RxXferSize = len;
    huart->ErrorCode = HAL_UART_ERROR_NONE;
    /* Enable the DMA Stream */
    HAL_DMA_Start(huart->hdmarx, (uint32_t)&RX_DR_REG(huart),
                  (uint32_t)rx_buffer, len);
    /*
     * Enable the DMA transfer for the receiver request by setting the DMAR bit
     * in the UART CR3 register
     */
    SET_BIT(huart->Instance->CR3, USART_CR3_DMAR);
    __HAL_UART_CLEAR_OREFLAG(huart);
    __HAL_UART_CLEAR_IDLEFLAG(huart);
    //__HAL_UART_ENABLE_IT(huart,UART_IT_IDLE);
    __HAL_UNLOCK(huart);
    return HAL_OK;
  } else {
    return HAL_BUSY;
  }
}

/**
 * @brief      send a couple of characters to uart
 * @param[in]  huart   pointer to the uart handle
 * @param[in]  p_data   pointer to the data buffer
 * @param[in]  size   data length to send
 * @return     the remaining size unsend, zero for success
 */
uint32_t uart_send(UART_HandleTypeDef *huart, uint8_t *p_data, uint16_t size) {
  uint32_t start_tick = HAL_GetTick();
  while (size) {
    WRITE_REG(RX_DR_REG(huart), *p_data);
    while (__HAL_UART_GET_FLAG(huart, UART_FLAG_TXE) != SET) {
      if (HAL_GetTick() - start_tick > UART_TIME_OUT)
        return size;
    }
    size--;
    p_data++;
  }
  return 0;
  // HAL_UART_Transmit(huart,pData,size,UART_TIME_OUT);
}

/**
 * @brief      send a couple of characters to uart (non-blocking)
 * @param[in]  huart   pointer to the uart handle
 * @param[in]  p_data   pointer to the data buffer
 * @param[in]  size   data length to send
 * @return      HAL status
 */
HAL_StatusTypeDef uart_send_async(UART_HandleTypeDef *huart, uint8_t *p_data,
                                  uint16_t size) {
  return HAL_UART_Transmit_DMA(huart, p_data, size);
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart) {
  huart->gState = HAL_UART_STATE_READY;
  if (huart == &host_uart) {
    __HAL_DMA_CLEAR_FLAG(host_uart.hdmatx, DMA_FLAG_TCIF0_4); // 0或4通道
    HAL_UART_DMAStop(&host_uart); // 传输完成以后关闭串口DMA,缺了这一句会死机
  }
}

#include "../base/rc.h"

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size) {
#if 0
  if (huart->Instance == UART5) {
    if (Size <= BUFF_SIZE) {
      HAL_UARTEx_ReceiveToIdle_DMA(&huart5, rx_buff,
                                   BUFF_SIZE * 2); // 接收完毕后重启
      sbus_frame_parse(&remoter, rx_buff);
      //			memset(rx_buff, 0, BUFF_SIZE);
    } else // 接收数据长度大于BUFF_SIZE，错误处理
    {
      HAL_UARTEx_ReceiveToIdle_DMA(&huart5, rx_buff,
                                   BUFF_SIZE * 2); // 接收完毕后重启
      memset(rx_buff, 0, BUFF_SIZE);
    }
  }
#endif
	if (huart->Instance == RC_UART){
		rc_uart_idle_handle(huart,Size);
	}
  #if USE_EXT_IMU_UART
  if(huart->Instance == EXT_IMU_UART){
    ext_uart_imu_idle_handle(huart);
	}
  #endif
}

void HAL_UART_RxErrorCallback(UART_HandleTypeDef *huart) {
  if(huart->Instance == RC_UART){
    rc_recv_dma_init(); // 重启
  }
}
