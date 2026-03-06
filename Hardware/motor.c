#include "motor.h"
//要求：初始化并驱动电机，接口为PB12，13，14，15
//int PWM_MAX = 7200;
//int PWM_MIN = -7200;
char stop=0;
void Motor_Init(void)//初始化电机
{
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB,ENABLE);	
	GPIO_InitTypeDef GPIO_Structure_Init;
	GPIO_Structure_Init.GPIO_Mode = GPIO_Mode_Out_PP;
	GPIO_Structure_Init.GPIO_Pin = GPIO_Pin_12|GPIO_Pin_13|GPIO_Pin_14|GPIO_Pin_15;
	GPIO_Structure_Init.GPIO_Speed = GPIO_Speed_50MHz;
	
	GPIO_Init(GPIOB,&GPIO_Structure_Init);
}
void Limit(int* MotorA,int* MotorB)//限幅，保证数值最大值和最小值
{
	if(*MotorA>PWM_MAX)
		*MotorA = PWM_MAX;
	if(*MotorB>PWM_MAX)
		*MotorB = PWM_MAX;
	
	if(*MotorA<PWM_MIN)
		*MotorA = PWM_MIN;
	if(*MotorB<PWM_MIN)
		*MotorB = PWM_MIN;
}

int ABS(int p)//求绝对值的函数
{
	int q;
	q = p>0?p:(-p);
	return q;
}


void Load(int moto1,int moto2)//赋值函数，这一步是将PID最终算出更新的的PWM数值加载到电极上，参数一个是左电机一个是右电机
{
	if(moto1>0)//数值大于0正转，小于0反转
	{
		Ain1=0;//这个是宏定义，意思是操作指定的GPIO口的输出电平，通过设定0和1改变转向
		Ain2=1;
	}
	else
	{
		Ain1=1;
		Ain2=0;
	}
	TIM_SetCompare1(TIM1,ABS(moto1));//把数值加载到ccr计数器制造pwm波形，在这之前要取绝对值
	if(moto2>0)
	{
		Bin1=1;
		Bin2=0;
	}   
	else
	{   
		Bin1=0;
		Bin2=1;
	}
	TIM_SetCompare4(TIM1,ABS(moto2));
}
void Stop(float* angle,float* Med_angle)
{
	if(ABS(*angle - *Med_angle)>75)Load(0,0),stop=1;
}
