#ifndef _CONTROL_H
#define _CONTROL_H
#include "sys.h"

int Turn(int gyro_Z,int RC);
int Velocity(int target,int encoder_left,int encoder_right);
int Vertical(float Med,float Angle,float gyro_Y);
void EXTI9_5_IRQHandler(void);

#endif
