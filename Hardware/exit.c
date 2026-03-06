#include "exit.h"
//要求：实现MPU6050外部中断，中断引脚在PB5上，这不是IIC通信引脚，只是中断引脚，MPU6050每次采集一次数据就会产生一个中断
void MPU6050Exti_Init(void)
{
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB | RCC_APB2Periph_AFIO,ENABLE);
	
	GPIO_InitTypeDef GPIO_Structure_Init;
	
	GPIO_Structure_Init.GPIO_Mode = GPIO_Mode_IPU;//配置为上拉输入，因为中断引脚产生中断时会产生一个下降沿
	GPIO_Structure_Init.GPIO_Pin = GPIO_Pin_5;
	GPIO_Structure_Init.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOB,&GPIO_Structure_Init);
	
	EXTI_InitTypeDef Exti_Init_Structure;
	
	Exti_Init_Structure.EXTI_Line = EXTI_Line5;//因为是PB5所以是第五条线
	Exti_Init_Structure.EXTI_LineCmd = ENABLE;
	Exti_Init_Structure.EXTI_Mode = EXTI_Mode_Interrupt;
	Exti_Init_Structure.EXTI_Trigger = EXTI_Trigger_Falling;
	EXTI_Init(&Exti_Init_Structure);
	
	GPIO_EXTILineConfig(GPIO_PortSourceGPIOB,GPIO_PinSource5);
	

}
	