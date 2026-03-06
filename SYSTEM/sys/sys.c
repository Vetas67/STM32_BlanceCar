#include "sys.h" 
//这里和头文件定义的是整个程序都会用到的数值以及函数

void NVIC_Config(void)
{	
	NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
	
	NVIC_InitTypeDef NVIC_Init_Structure;
	
	NVIC_Init_Structure.NVIC_IRQChannel = EXTI9_5_IRQn;//MPU6050的中断配置
	NVIC_Init_Structure.NVIC_IRQChannelCmd = ENABLE;
	NVIC_Init_Structure.NVIC_IRQChannelPreemptionPriority = 0;//设置为最高优先级
	NVIC_Init_Structure.NVIC_IRQChannelSubPriority = 0;
	
	NVIC_Init(&NVIC_Init_Structure);
	
	NVIC_Init_Structure.NVIC_IRQChannel = USART1_IRQn;//串口通信的中断配置
	NVIC_Init_Structure.NVIC_IRQChannelCmd = ENABLE;
	NVIC_Init_Structure.NVIC_IRQChannelPreemptionPriority = 2;
	NVIC_Init_Structure.NVIC_IRQChannelSubPriority = 2;
	
	NVIC_Init(&NVIC_Init_Structure);
	
	NVIC_Init_Structure.NVIC_IRQChannel = USART3_IRQn;//蓝牙通信的中断配置
	NVIC_Init_Structure.NVIC_IRQChannelCmd = ENABLE;
	NVIC_Init_Structure.NVIC_IRQChannelPreemptionPriority = 2;
	NVIC_Init_Structure.NVIC_IRQChannelSubPriority = 1;
	
	NVIC_Init(&NVIC_Init_Structure);
}
