#include "pwm.h"
/*要求：初始化两个PWM输出，一个在PA8，一个在PA11，用的定时器是TIM1，通过编码器捕获到的速度以及MPU6050的数据对于CCR填装，实现PWM的输出*/
void PWM_InitTIM1(uint16_t psc,uint16_t per)
{
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA,ENABLE);
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM1,ENABLE);
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO,ENABLE);
	GPIO_InitTypeDef GPIO_Structure_Init;
	GPIO_Structure_Init.GPIO_Mode = GPIO_Mode_AF_PP;//复用推挽输出
	GPIO_Structure_Init.GPIO_Pin = GPIO_Pin_8|GPIO_Pin_11;//应该是对应TIM1的OC1和4
	GPIO_Structure_Init.GPIO_Speed = GPIO_Speed_50MHz;
	
	GPIO_Init(GPIOA,&GPIO_Structure_Init);
	
	TIM_TimeBaseInitTypeDef TIM_Structure_Init;
	TIM_TimeBaseStructInit(&TIM_Structure_Init);
	TIM_Structure_Init.TIM_ClockDivision = TIM_CKD_DIV1;//设置滤波分频，不过我们不怎么需要
	TIM_Structure_Init.TIM_CounterMode = TIM_CounterMode_Up;//向上计数
	TIM_Structure_Init.TIM_Period = per;
	TIM_Structure_Init.TIM_Prescaler = psc;
	//TIM_Structure_Init.TIM_RepetitionCounter = 0;	
	TIM_TimeBaseInit(TIM1,&TIM_Structure_Init);
	
	TIM_OCInitTypeDef TIMOC_Init_Structure;//初始化输出比较
	TIMOC_Init_Structure.TIM_OCMode = TIM_OCMode_PWM1;//PWM1模式
	TIMOC_Init_Structure.TIM_OCPolarity = TIM_OCPolarity_High;//高电平为有效电平
	TIMOC_Init_Structure.TIM_OutputState = TIM_OutputState_Enable;//输出使能
	TIMOC_Init_Structure.TIM_Pulse = 0;//初始脉冲为0，即速度为0(ccr)
	
	TIM_OC1Init(TIM1,&TIMOC_Init_Structure);
	TIM_OC4Init(TIM1,&TIMOC_Init_Structure);//配置通道一和四
	
	TIM_CtrlPWMOutputs(TIM1,ENABLE);//MOE主输出使能，对于高级定时器TIM1来说这个函数是必要的否则无法输出PWM波形
		
	TIM_OC1PreloadConfig(TIM1,TIM_OCPreload_Enable);
	TIM_OC4PreloadConfig(TIM1,TIM_OCPreload_Enable);//这几个是预装载寄存器使能的配置，它们是高级定时器的函数，高级定时器需要使能这些预装载寄存器，才可以对CCR，ARR进行操作
	TIM_ARRPreloadConfig(TIM1,ENABLE);
	
	TIM_Cmd(TIM1,ENABLE);
}
