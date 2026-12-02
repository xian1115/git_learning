#include "dji_motor.h"
#include "can.h"
#include "memory.h"
#include "stdlib.h"

/* 以下仅在 dji_motor.c 内部使用 */
static CANInstance motor[4];
static CANInstance can_bus;
static float current_filter = 0.9f;

/* 对外共享的电机反馈数据(CAN中断里写, 控制中断里读, 必须 volatile) */
volatile DJI_Motor_Measure_s motor_measure[4];

void MotorInit(void)
{
  /* 1. 配置电机的基本参数 */
  can_bus.can_handle = &hcan1;
  can_bus.txconf.StdId = 0x200;
  can_bus.txconf.IDE = CAN_ID_STD;
  can_bus.txconf.RTR = CAN_RTR_DATA;
  can_bus.txconf.DLC = 8;

  for(int i=0;i<4;i++)
  {
  motor[i].txconf.StdId = 0x200;               // 发送id (控制报文)
  motor[i].txconf.IDE = CAN_ID_STD;            // 使用标准id
  motor[i].txconf.RTR = CAN_RTR_DATA;          // 发送数据帧
  motor[i].txconf.DLC = 8;                     // 发送长度为8
  motor[i].can_handle = &hcan1;
  motor[i].tx_id = 0x200;
  motor[i].rx_id = 0x201 + i;                      // 接收id (反馈报文)
  }

  /* 2. 配置这个电机的过滤器 —— 必须在 HAL_CAN_Start() 之前写入硬件 */
CAN_FilterTypeDef can_filter_conf;
static uint8_t can1_filter_idx = 0; // 给CAN1分配过滤器用

// ================== 配置 1号电机 (0x201) 和 2号电机 (0x202) ==================
can_filter_conf.FilterBank = can1_filter_idx++; // 占用 0号 FilterBank
can_filter_conf.FilterMode = CAN_FILTERMODE_IDLIST; // 列表模式
can_filter_conf.FilterScale = CAN_FILTERSCALE_16BIT; // 16位模式
can_filter_conf.FilterFIFOAssignment = CAN_RX_FIFO0; // 全塞进 FIFO0
can_filter_conf.FilterActivation = CAN_FILTER_ENABLE;

// 1号电机的 ID 放入 High
can_filter_conf.FilterIdHigh = (0x201 << 5); 
// 2号电机的 ID 放入 Low
can_filter_conf.FilterIdLow  = (0x202 << 5); 
// 列表模式下，Mask 随便填，无效
can_filter_conf.FilterMaskIdHigh = 0;
can_filter_conf.FilterMaskIdLow  = 0;

HAL_CAN_ConfigFilter(&hcan1, &can_filter_conf);

// ================== 配置 3号电机 (0x203) 和 4号电机 (0x204) ==================
can_filter_conf.FilterBank = can1_filter_idx++; // 占用 1号 FilterBank

// 3号电机的 ID 放入 High
can_filter_conf.FilterIdHigh = (0x203 << 5); 
// 4号电机的 ID 放入 Low
can_filter_conf.FilterIdLow  = (0x204 << 5); 


  if (HAL_CAN_ConfigFilter(&hcan1, &can_filter_conf) != HAL_OK)
  {
    Error_Handler();
  }

  /* 3. 初始化CAN服务 */
  HAL_CAN_Start(&hcan1);
  HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);
  HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO1_MSG_PENDING);

  // HAL_CAN_Start(&hcan2);
  // HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO0_MSG_PENDING);
  // HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO1_MSG_PENDING);
}

void MotorDataRead(uint8_t i)
{
    if (motor[i].rx_len < 7) return;   //  固定 8 字节

    // 1. 提取转子机械角度 (0~8191)
    // 高字节在前，低字节在后，组合成16位无符号整数
    motor_measure[i].ecd = (uint16_t)((motor[i].rx_buff[0] << 8) | motor[i].rx_buff[1]);

    // 2. 提取转子转速(RPM)，注意这里是有符号数，需要强制转换
    motor_measure[i].speed_rpm = (int16_t)((motor[i].rx_buff[2] << 8) | motor[i].rx_buff[3]);

    // 3. 提取实际转矩电流: 原始值存 real_current, 安培值存 current_amp
    int16_t raw_current = (int16_t)((motor[i].rx_buff[4] << 8) | motor[i].rx_buff[5]);
    motor_measure[i].real_current = raw_current;                     
    motor_measure[i].current_amp  = raw_current * 20.0f / 16384.0f;   

    // 4. 提取电机温度 
    motor_measure[i].temperature = motor[i].rx_buff[6];

    // 计算单圈角度：ecd / 8192 * 360
    motor_measure[i].angle_single_round = (float)motor_measure[i].ecd * 360.0f / 8192.0f;
}



static void CANFIFOxCallback(CAN_HandleTypeDef *hcan, uint32_t fifox)
{
  static CAN_RxHeaderTypeDef rxconf; 
  uint8_t can_rx_buff[8];
  
  
  while (HAL_CAN_GetRxFifoFillLevel(hcan, fifox)) 
  {
    HAL_CAN_GetRxMessage(hcan, fifox, &rxconf, can_rx_buff); // 从FIFO中获取数
    if (rxconf.StdId < 0x201 || rxconf.StdId > 0x204) continue;
    uint8_t index = (uint8_t)(rxconf.StdId - 0x201);
    // 如果句柄匹配，且接收到的ID符合
    if (hcan == motor[index].can_handle && rxconf.StdId == motor[index].rx_id)
    {
      motor[index].rx_len = rxconf.DLC;                      
      memcpy(motor[index].rx_buff, can_rx_buff, rxconf.DLC); // 消息拷贝到对应实例
      motor_measure[index].last_ecd = motor_measure[index].ecd;
      
      // 解析电机数据(实现见文件开头 MotorDataRead)
      MotorDataRead(index); 
      
      // 角速度一阶低通滤波
      motor_measure[index].speed_aps = (1.0f - 0.85f) * motor_measure[index].speed_aps + 0.85f * (360.0f / 60.0f) * (float)motor_measure[index].speed_rpm;

      // 电流一阶低通滤波
      motor_measure[index].real_current_handle = (1.0f - current_filter) * motor_measure[index].real_current_handle + current_filter * (float)motor_measure[index].real_current;  // [改动5] 用原始计数滤?: ? real_current / current 同量?, 三条曲线才能在同?坐标系对?
      
      // 多圈角度计算 (利用跨度阈值判断是否越过零点)
      if (motor_measure[index].ecd - motor_measure[index].last_ecd > 4096)
      {
        motor_measure[index].total_round--;
      }
      else if (motor_measure[index].ecd - motor_measure[index].last_ecd < -4096)
      {
        motor_measure[index].total_round++;
      }
      
      motor_measure[index].total_angle = motor_measure[index].total_round * 360 + motor_measure[index].angle_single_round;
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

void MotorCurrentSend(int16_t current[4])
{
if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) == 0)
    {
        //等待邮箱空闲
    }
    else
    {
    can_bus.tx_buff[0] = (uint8_t)(current[0] >> 8);
    can_bus.tx_buff[1] = (uint8_t)(current[0] & 0x00FF);
    
    can_bus.tx_buff[2] = (uint8_t)(current[1] >> 8);
    can_bus.tx_buff[3] = (uint8_t)(current[1] & 0x00FF);
    
    can_bus.tx_buff[4] = (uint8_t)(current[2] >> 8);
    can_bus.tx_buff[5] = (uint8_t)(current[2] & 0x00FF);
    
    can_bus.tx_buff[6] = (uint8_t)(current[3] >> 8);
    can_bus.tx_buff[7] = (uint8_t)(current[3] & 0x00FF);

HAL_CAN_AddTxMessage(can_bus.can_handle, &can_bus.txconf, can_bus.tx_buff, &can_bus.tx_mailbox);
      
    }
}
