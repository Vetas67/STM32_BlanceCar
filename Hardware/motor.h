#ifndef _MOTOR_H
#define _MOTOR_H

#include "sys.h"
void Motor_Init(void);
void Limit(int* MotorA,int* MotorB);
void Load(int moto1,int moto2);
void Stop(float* angle,float* Med_angle);
int ABS(int p);

#define Ain1 PBout(14)//调整指定PB口数值
#define Ain2 PBout(15)

#define Bin1 PBout(13)
#define Bin2 PBout(12)


#endif
