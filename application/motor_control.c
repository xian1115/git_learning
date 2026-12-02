#include "remote_control.h"
#include "dji_motor.h"
#include "pid.h"
#include "main.h"
#include "tim.h"
#include "motor_control.h"
#include <math.h>

//角度环和速度环变量
// float angle_ref;
// float angle_measure;
// float angle_output;
static PIDInstance speed_PID[4];
static float speed_ref[4];
static float speed_measure[4];
static float speed_output[4];

static void StopMotors(void)
{
    for (int i = 0; i < 4; i++) {
        speed_ref[i] = 0;
        speed_measure[i] = 0;
        PIDClear(&speed_PID[i]);
    }
    int16_t z[4] = {0};
    MotorCurrentSend(z);
}

void MotorControlInit(void)
{
    PID_Init_Config_s speed_pid_config = {
        .Kp = 1.0f,         //1.4
        .Ki = 10.0f,         //10.0
        .Kd = 0.0f,         //0.0
        .MaxOut = 3000.0f,
        .IntegralLimit = 3000.0f
    };
    // PID_Init_Config_s angle_pid_config = {
    //     .Kp = 0.0f,         //90.0
    //     .Ki = 0.0f,         //0.0
    //     .Kd = 0.0f,         //2.0
    //     .MaxOut = 3000.0f,
    //     .IntegralLimit = 0.0f
    // };

    for (int i = 0; i < 4; i++)
    {
        PIDInit(&speed_PID[i], &speed_pid_config, 0.001f);
    }

    

    HAL_TIM_Base_Start_IT(&htim6);
}

// 电机控制任务，1ms调用一次
// SWA: 大于0：电机闭环控制  小于0：电机不动
// SWB：大于0：矩形波控制    小于0：角度环
// SWC：大于0：采用遥控器的值；  小于0：采用矩形波
void MotorControlTask(int16_t vx, int16_t vy, int16_t wz)
{
    // 遥控器掉线/超时
    if (RC_IsOnline() == 0 || (HAL_GetTick() - RC_GetLastRxTick()) > 100) {
        StopMotors();
        return;
    }

    if(rc_data.SWA > 0)
    {
    if(vx>-50 && vx<=50) vx = 0;
    if(vy>-50 && vy<=50) vy = 0;
    if(wz>-50 && wz<=50) wz = 0;
    int16_t scale = 40; 
    int16_t vx_scaled = vx * scale;
    int16_t vy_scaled = vy * scale;
    int16_t wz_scaled = wz * scale;

    speed_ref[0] =  1*(vx_scaled - vy_scaled - wz_scaled); // 左前
    speed_ref[1] =  -1*(vx_scaled + vy_scaled + wz_scaled); // 右前
    speed_ref[3] =  -1*(vx_scaled + vy_scaled - wz_scaled); // 左后
    speed_ref[2] =  1*(vx_scaled - vy_scaled + wz_scaled); // 右后

    // speed_ref[0] = -2000;   
    // speed_ref[1] =  2000;   
    // speed_ref[3] =  2000;  
    // speed_ref[2] = -2000;  

    int16_t max_speed = 0;
    for (int i = 0; i < 4; i++) {
        if (fabsf(speed_ref[i]) > max_speed) {
            max_speed = fabsf(speed_ref[i]);
        }
    }

    int16_t limit = 10000; // 电机极限，暂时不确定
    if (max_speed > limit) {
        for (int i = 0; i < 4; i++) {
            speed_ref[i] = speed_ref[i] * limit / max_speed;
        }
    }



    // 发送电流给电机

    int16_t current[4];
    for (int i = 0; i < 4; i++)
    {
        speed_measure[i] = motor_measure[i].speed_aps;          // 接反馈，单位 deg/s
        speed_output[i]  = PIDCalculate(&speed_PID[i], speed_measure[i], speed_ref[i]);
        current[i]       = (int16_t)speed_output[i];           
    }
    MotorCurrentSend(current);

                }
            else
            {
                    // 失能电机
                    for (int i = 0; i < 4; i++)
                    {
                    speed_ref[i]     = 0;
                    speed_measure[i] = 0;
                    PIDClear(&speed_PID[i]);  //清除PID
                    }
        int16_t current[4] = {0};
        MotorCurrentSend(current);

            }
}                                    // 速度环目标速度，单位度/秒

// void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
// {
//     if (htim->Instance == TIM6) // 1ms定时器
//     {
//         MotorControlTask();
//     }
// }
