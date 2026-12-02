#ifndef _MOTOR_CONTROL_H
#define _MOTOR_CONTROL_H

#include "main.h"

void MotorControlInit(void);
void MotorControlTask(int16_t vx, int16_t vy, int16_t wz);

#endif