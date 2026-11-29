#include "dji_motor.h"
#include "can.h"
#include "memory.h"
#include "stdlib.h"

CANInstance motor1;
DJI_Motor_Measure_s motor1_measure;
float current_filter = 0.9f;

void MotorInit(void)
{
  /* 1. 配置电机的基本参数 */
  motor1.txconf.StdId = 0x200;               // 发送id (控制报文)
  motor1.txconf.IDE = CAN_ID_STD;            // 使用标准id
  motor1.txconf.RTR = CAN_RTR_DATA;          // 发送数据帧
  motor1.txconf.DLC = 8;                     // 发送长度为8
  motor1.can_handle = &hcan1;
  motor1.tx_id = 0x200;
  motor1.rx_id = 0x201;                      // 接收id (反馈报文)

  /* 2. 配置这个电机的过滤器 —— 必须在 HAL_CAN_Start() 之前写入硬件 */
  CAN_FilterTypeDef can_filter_conf;
  static uint8_t can1_filter_idx = 0, can2_filter_idx = 14; // 0-13给can1用,14-27给can2用
  can_filter_conf.FilterMode = CAN_FILTERMODE_IDLIST;
  can_filter_conf.FilterScale = CAN_FILTERSCALE_16BIT;
  can_filter_conf.FilterFIFOAssignment = (motor1.tx_id & 1) ? CAN_RX_FIFO0 : CAN_RX_FIFO1;
  can_filter_conf.SlaveStartFilterBank = 14;

  can_filter_conf.FilterIdLow      = motor1.rx_id << 5;
  can_filter_conf.FilterIdHigh     = motor1.rx_id << 5;
  can_filter_conf.FilterMaskIdLow  = motor1.rx_id << 5;
  can_filter_conf.FilterMaskIdHigh = motor1.rx_id << 5;
  can_filter_conf.FilterBank = motor1.can_handle == &hcan1 ? (can1_filter_idx++) : (can2_filter_idx++);
  can_filter_conf.FilterActivation = CAN_FILTER_ENABLE;
  if (HAL_CAN_ConfigFilter(&hcan1, &can_filter_conf) != HAL_OK)
  {
    Error_Handler();
  }

  /* 3. 初始化CAN服务 */
  HAL_CAN_Start(&hcan1);
  HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);
  HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO1_MSG_PENDING);

  HAL_CAN_Start(&hcan2);
  HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO0_MSG_PENDING);
  HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO1_MSG_PENDING);
}

void MotorDataRead(void)
{
    if (motor1.rx_len < 7) return;   //  固定 8 字节

    // 1. 提取转子机械角度 (0~8191)
    // 高字节在前，低字节在后，组合成16位无符号整数
    motor1_measure.ecd = (uint16_t)((motor1.rx_buff[0] << 8) | motor1.rx_buff[1]);

    // 2. 提取转子转速(RPM)，注意这里是有符号数，需要强制转换
    motor1_measure.speed_rpm = (int16_t)((motor1.rx_buff[2] << 8) | motor1.rx_buff[3]);

    // 3. 提取实际转矩电流: 原始值存 real_current, 安培值存 current_amp
    int16_t raw_current = (int16_t)((motor1.rx_buff[4] << 8) | motor1.rx_buff[5]);
    motor1_measure.real_current = raw_current;                     
    motor1_measure.current_amp  = raw_current * 20.0f / 16384.0f;   

    // 4. 提取电机温度 
    motor1_measure.temperature = motor1.rx_buff[6];

    // 计算单圈角度：ecd / 8192 * 360
    motor1_measure.angle_single_round = (float)motor1_measure.ecd * 360.0f / 8192.0f;
}



static void CANFIFOxCallback(CAN_HandleTypeDef *hcan, uint32_t fifox)
{
  static CAN_RxHeaderTypeDef rxconf; 
  uint8_t can_rx_buff[8];
  
  // 只要 FIFO 不为空，就一直把数据读出
  while (HAL_CAN_GetRxFifoFillLevel(hcan, fifox)) 
  {
    HAL_CAN_GetRxMessage(hcan, fifox, &rxconf, can_rx_buff); // 从FIFO中获取数
    
    // 如果句柄匹配，且接收到的ID符合
    if (hcan == motor1.can_handle && rxconf.StdId == motor1.rx_id)
    {
      motor1.rx_len = rxconf.DLC;                      
      memcpy(motor1.rx_buff, can_rx_buff, rxconf.DLC); // 消息拷贝到对应实例
      motor1_measure.last_ecd = motor1_measure.ecd;
      
      // 解析电机数据(实现见文件开头 MotorDataRead)
      MotorDataRead(); 
      
      // 角速度一阶低通滤波
      motor1_measure.speed_aps = (1.0f - 0.85f) * motor1_measure.speed_aps + 0.85f * (360.0f / 60.0f) * (float)motor1_measure.speed_rpm;

      // 电流一阶低通滤波
      motor1_measure.real_current_handle = (1.0f - current_filter) * motor1_measure.real_current_handle + current_filter * (float)motor1_measure.real_current;  // [改动5] 用原始计数滤?: ? real_current / current 同量?, 三条曲线才能在同?坐标系对?
      
      // 多圈角度计算 (利用跨度阈值判断是否越过零点)
      if (motor1_measure.ecd - motor1_measure.last_ecd > 4096)
      {
        motor1_measure.total_round--;
      }
      else if (motor1_measure.ecd - motor1_measure.last_ecd < -4096)
      {
        motor1_measure.total_round++;
      }
      
      motor1_measure.total_angle = motor1_measure.total_round * 360 + motor1_measure.angle_single_round;
    }
  }
  return;
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CANFIFOxCallback(hcan, CAN_RX_FIFO0);
}

void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CANFIFOxCallback(hcan, CAN_RX_FIFO1);
}

void MotorCurrentSend(int16_t current)
{
if (HAL_CAN_GetTxMailboxesFreeLevel(motor1.can_handle) == 0)
    {
        // 等待邮箱空闲
    }
    else
    {
      motor1.tx_buff[0] = (uint8_t)(current >> 8);      //高八位
      motor1.tx_buff[1] = (uint8_t)(current & 0x00ff);  //低八位
      motor1.tx_buff[2] = 0;
      motor1.tx_buff[3] = 0;
      motor1.tx_buff[4] = 0;
      motor1.tx_buff[5] = 0;
      motor1.tx_buff[6] = 0;
      motor1.tx_buff[7] = 0;

      HAL_CAN_AddTxMessage(motor1.can_handle, &motor1.txconf, motor1.tx_buff, &motor1.tx_mailbox);
      
    }
}
