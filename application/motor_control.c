#include "remote_control.h"
#include "dji_motor.h"
#include "pid.h"
#include "main.h"
#include "tim.h"
#include "motor_control.h"

PIDInstance speed_PID;
PIDInstance angle_PID;

//角度环和速度环变量
float angle_ref;
float angle_measure;
float angle_output;
float speed_ref;
float speed_measure;
float speed_output;
float output;
//矩形波生成变量
uint32_t time_cnt = 0;

void MotorControlInit(void)
{
    PID_Init_Config_s speed_pid_config = {
        .Kp = 1.4f,         //1.4
        .Ki = 10.0f,         //10.0
        .Kd = 0.0f,         //0.0
        .MaxOut = 8000.0f,
        .IntegralLimit = 3000.0f
    };
    PID_Init_Config_s angle_pid_config = {
        .Kp = 0.0f,         //90.0
        .Ki = 0.0f,         //0.0
        .Kd = 0.0f,         //2.0
        .MaxOut = 3000.0f,
        .IntegralLimit = 0.0f
    };

    PIDInit(&speed_PID,&speed_pid_config,0.001f);
    PIDInit(&angle_PID,&angle_pid_config,0.001f);

    HAL_TIM_Base_Start_IT(&htim6);
}

// 电机控制任务，1ms调用一次
// SWA: 大于0：电机闭环控制  小于0：电机不动
// SWB：大于0：矩形波控制    小于0：角度环
// SWC：大于0：采用遥控器的值；  小于0：采用矩形波
void MotorControlTask(void)
{
    if(rc_data.SWA > 0)
    {
        if(rc_data.SWB > 0)         // 速度环控制
        {
            if(rc_data.SWC >= 0)     // 采用遥控器的值
            {
                speed_ref = (float)(rc_data.rocker_r1) / 784.0f * 3000.0f;      // 目标速度，单位度/秒
                speed_measure = motor1_measure.speed_aps;                        // 实际速度，单位度/秒
                speed_output = PIDCalculate(&speed_PID, speed_measure, speed_ref);
            }
            else if (rc_data.SWC < 0)     // 采用矩形波
            {
                time_cnt++;
                if(time_cnt >= 5000)      // 5s切换一次
                {
                    if(speed_ref >= 0)        speed_ref = -3000;
                    else if(speed_ref < 0)    speed_ref = 3000;
                    time_cnt = 0;
                }
                speed_measure = motor1_measure.speed_aps;       // 实际速度，单位度/秒
                speed_output = PIDCalculate(&speed_PID, speed_measure, speed_ref);
            }
        }
        else if (rc_data.SWB < 0)     // 角度环控制
        {
            angle_measure = motor1_measure.total_angle; 
            if(rc_data.SWC > 0)          // 实际角度，单位度
            {
                angle_ref += (float)(rc_data.rocker_r1) / 784.0f * 360.0f * 0.001f;  // 目标角度，单位度/秒
                angle_measure = motor1_measure.total_angle;
                angle_output = PIDCalculate(&angle_PID, angle_measure, angle_ref);

                speed_ref = angle_output;         
                speed_measure = motor1_measure.speed_aps;           // 实际速度，单位度/秒
                speed_output = PIDCalculate(&speed_PID, speed_measure,speed_ref);
            }
            else if (rc_data.SWC < 0)     // 采用矩形波
            {
                time_cnt++;
                if(time_cnt >= 5000)      // 5s切换一次
                {
                    if(angle_ref >= 0)        angle_ref = -3000;
                    else if(angle_ref < 0)    angle_ref = 3000;
                    time_cnt = 0;
                }
                angle_measure = motor1_measure.total_angle;       // 实际速度，单位度/秒
                angle_output = PIDCalculate(&angle_PID, angle_measure, angle_ref);
                
                speed_ref = angle_output;         
                speed_measure = motor1_measure.speed_aps;           // 实际速度，单位度/秒
                speed_output = PIDCalculate(&speed_PID, speed_measure,speed_ref);
            }
        }
    // 发送电流给电机
                output = speed_output;
                MotorCurrentSend((int16_t)output);
                }
            else
            {
                    // 失能电机
                MotorCurrentSend(0);
    // 清除PID
                PIDClear(&speed_PID);
                PIDClear(&angle_PID);
            }
}                                    // 速度环目标速度，单位度/秒

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM6) // 1ms定时器
    {
        MotorControlTask();
    }
}
