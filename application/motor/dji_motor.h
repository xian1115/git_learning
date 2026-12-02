#ifndef _DJI_MOTOR_H
#define _DJI_MOTOR_H

#include "main.h"

typedef struct
{
  CAN_HandleTypeDef *can_handle; // can句柄
  CAN_TxHeaderTypeDef txconf;    //can报文发送配置
  uint32_t tx_id;                // 发送id
  uint32_t tx_mailbox;           // CAN消息填入的邮箱号
  uint8_t tx_buff[8];            // 发送缓存
  uint8_t rx_buff[8];            // 接收缓存
  uint32_t rx_id;                // 接收id
  uint8_t rx_len;                // 接收长度,可能为0-8
} CANInstance;

/* 2. DJI电机CAN反馈信息结构*/
typedef struct
{
  // 原始数据
  uint16_t ecd;                  // 0-8191,刻度总共有8192格
  int16_t speed_rpm;             // 转速,单位为rpm
  int16_t real_current;          // 实际电流
  float   current_amp;           //实际电流, 单位A (20A/16384 换算)
  uint8_t temperature;           // 温度 Celsius
  
  // 处理后的数据
  float   real_current_handle;   
  float speed_aps;               // 角速度（度/秒）
  uint16_t last_ecd;             // 上一次读取的编码器值
  float angle_single_round;      // 单圈角度
  float total_angle;             // 总角度,注意方向
  int32_t total_round;           // 总圈数,注意方向
} DJI_Motor_Measure_s;

/* motor[] 与 can_bus 已改为 dji_motor.c 内部 static, 不再对外暴露 */
extern volatile  DJI_Motor_Measure_s motor_measure[4];

void MotorInit(void);
void MotorCurrentSend(int16_t current[4]);

#endif