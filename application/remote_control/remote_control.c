#include "remote_control.h"
#include "usart.h"

/* 对外共享的遥控器数据(订阅者: main.c / motor_control.c) */
volatile RC_ctrl_t rc_data;      

/* 以下仅在 remote_control.c 内部使用, 不对外暴露 */
static uint8_t buf[25];
static int16_t CH[16];
static uint8_t start_byte;
static uint8_t stop_byte;
static uint8_t flag_byte;
static volatile uint32_t last_rx_time = 0;

static volatile uint8_t  rc_online = 0;     

/* 链路状态用接口函数对外提供, 不再暴露变量本身 */
uint8_t RC_IsOnline(void)
{
    return rc_online;
}

uint32_t RC_GetLastRxTick(void)
{
    return last_rx_time;
}

void RemoteControlInit(void)
{
    HAL_UARTEx_ReceiveToIdle_DMA(&huart3, buf, 25);
    // 关闭dma half transfer中断防止两次进入HAL_UARTEx_RxEventCallback()
    // 这是HAL库的一个设计失误，发生DMA传输完成/半完成以及串口IDLE中断都会触发HAL_UARTEx_RxEventCallback()
    // 我们只希望处理第一种和第三种情况，因此直接关闭DMA半传输中断
    __HAL_DMA_DISABLE_IT(huart3.hdmarx, DMA_IT_HT);
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart,uint16_t size)
{
  if(huart == &huart3){

    if(size == 25 && buf[0] == 0x0F){

      last_rx_time = HAL_GetTick();
      start_byte = buf[0];
      flag_byte = buf[23];
      stop_byte = buf[24];

      CH[0] = (((int16_t)buf[1] >> 0 | ((int16_t)buf[2] << 8 )) & 0x07FF) - 1024;
      CH[1] = (((int16_t)buf[2] >> 3 | ((int16_t)buf[3] << 5 )) & 0x07FF) - 1024;
      CH[2] = (((int16_t)buf[3] >> 6 | ((int16_t)buf[4] << 2 ) | ((int16_t)buf[5] << 10)) & 0x07FF) - 1024;
      CH[3] = (((int16_t)buf[5] >> 1 | ((int16_t)buf[6] << 7 )) & 0x07FF) - 1024;
      CH[4] = (((int16_t)buf[6] >> 4 | ((int16_t)buf[7] << 4 )) & 0x07FF) - 1024;
      CH[5] = (((int16_t)buf[7] >> 7 | ((int16_t)buf[8] << 1 ) | ((int16_t)buf[9] << 9)) & 0x07FF) - 1024;
      CH[6] = (((int16_t)buf[9] >> 2 | ((int16_t)buf[10] << 6)) & 0x07FF) - 1024;
      CH[7] = (((int16_t)buf[10] >> 5 | ((int16_t)buf[11] << 3 )) & 0x07FF) - 1024; 
      CH[8] = (((int16_t)buf[12] >> 0 | ((int16_t)buf[13] << 8 )) & 0x07FF) - 1024;
      CH[9] = (((int16_t)buf[13] >> 3 | ((int16_t)buf[14] << 5 )) & 0x07FF) - 1024;
        
        rc_data.rocker_r_ = CH[0];    
        rc_data.rocker_r1 = CH[1];    
        rc_data.rocker_l1 = CH[2];    
        rc_data.rocker_l_ = CH[3];    
        rc_data.SWA       = CH[4];    
        rc_data.SWB       = CH[5];    
        rc_data.SWC       = CH[6];    
        rc_data.SWD       = CH[7];    
        rc_data.VRA       = CH[8];    
        rc_data.VRB       = CH[9];    
        
        rc_data.byte_lose = (flag_byte >> 2) & 0x01;
        rc_data.error_protect = (flag_byte >> 3) & 0x01;

        rc_online = 1;     
    }  
  HAL_UARTEx_ReceiveToIdle_DMA(&huart3,buf,25);
  __HAL_DMA_DISABLE_IT(huart3.hdmarx,DMA_IT_HT);
  }
}
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if(huart == &huart3){
    __HAL_UART_CLEAR_OREFLAG(huart);
    __HAL_UART_CLEAR_NEFLAG(huart);
    __HAL_UART_CLEAR_FEFLAG(huart);
    __HAL_UART_CLEAR_PEFLAG(huart);

    HAL_UARTEx_ReceiveToIdle_DMA(&huart3,buf,25);
    __HAL_DMA_DISABLE_IT(huart3.hdmarx,DMA_IT_HT);
  }
}