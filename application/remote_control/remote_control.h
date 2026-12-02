#ifndef _REMOTE_CONTROL_H
#define _REMOTE_CONTROL_H

#include "main.h"

typedef struct
{
    
    int16_t rocker_l_; 
    int16_t rocker_l1; 
    int16_t rocker_r_; 
    int16_t rocker_r1; 

    int16_t SWA;      
    int16_t SWB;      
    int16_t SWC;      
    int16_t SWD;      

    int16_t VRA;      
    int16_t VRB;      

    uint8_t error_protect; 
    uint8_t byte_lose;     

} RC_ctrl_t;

extern volatile  RC_ctrl_t rc_data;

void RemoteControlInit(void);

/* 链路状态查询: 断线判定用, 替代直接读全局变量 */
uint8_t  RC_IsOnline(void);
uint32_t RC_GetLastRxTick(void);

#endif