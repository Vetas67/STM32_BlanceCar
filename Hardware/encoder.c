#include "encoder.h"

/*要求：初始化TIM2和4并配置中断和编码器计数，中断应该可以去掉，因为我们随时在手动读取编码器数值，读取编码器数值后会清零，因为编码器数值
相当于走过的路程，通过这段路程除以所用时间就是速度，所以数值要经常清零重新计算速度，可以尝试使用主从触发，当编码器到达一定数值后触发定时器
ccr清零，并记录下ccr数值，ccr数值相当于用时，从而计算出速度*/


void Encoder_Init_TIM2(void)
{
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA,ENABLE);
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2,ENABLE);
	
	GPIO_InitTypeDef GPIO_Structure_Init;
	GPIO_Structure_Init.GPIO_Mode = GPIO_Mode_IN_FLOATING;//浮空输入
	GPIO_Structure_Init.GPIO_Pin = GPIO_Pin_0|GPIO_Pin_1;//TIM2的OC1，2
	GPIO_Structure_Init.GPIO_Speed = GPIO_Speed_50MHz;// 其实这个速度不需要填写，因为这里是读取数据，这个速度实际上是输出速度
	
	GPIO_Init(GPIOA,&GPIO_Structure_Init);
	
	TIM_TimeBaseInitTypeDef TIM_Structure_Init;
	TIM_Structure_Init.TIM_ClockDivision = TIM_CKD_DIV1;//设置滤波分频，不过我们不怎么需要
	TIM_Structure_Init.TIM_CounterMode = TIM_CounterMode_Up;//向上计数
	TIM_Structure_Init.TIM_Period = 65535;//计满
	TIM_Structure_Init.TIM_Prescaler = 0;//不分频
	TIM_Structure_Init.TIM_RepetitionCounter = 0;	
	TIM_TimeBaseInit(TIM2,&TIM_Structure_Init);
	
	TIM_EncoderInterfaceConfig(TIM2,TIM_EncoderMode_TI12,TIM_ICPolarity_Rising,TIM_ICPolarity_Rising);//这里是用于配置编码器的，选择TI1和TI2都计次，设置两个相都为上升沿为有效电平，即不反相，
	
	TIM_ICInitTypeDef TIMIC_Structure_Init;
	TIM_ICStructInit(&TIMIC_Structure_Init);
	TIMIC_Structure_Init.TIM_ICFilter = 10;//只需要配置一个滤波器就可以了，其他参数用函数默认配置
	TIM_ICInit(TIM2,&TIMIC_Structure_Init);//配置输入捕获
	
	//TIM_ClearFlag(TIM2,TIM_FLAG_Update);//先清除标志位在配置更新中断，因为配置好计数器之后会默认产生一个更新标志位
	TIM_ITConfig(TIM2,TIM_IT_Update,ENABLE);//配置更新中断
	
	TIM_SetCounter(TIM2,0);//设置初始计数值为0
	
	TIM_Cmd(TIM2,ENABLE);
}

void Encoder_Init_TIM4(void)
{
	
	
	
	
	
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA,ENABLE);
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3,ENABLE);
	
	GPIO_InitTypeDef GPIO_Structure_Init;
	GPIO_Structure_Init.GPIO_Mode = GPIO_Mode_IN_FLOATING;
	GPIO_Structure_Init.GPIO_Pin = GPIO_Pin_6|GPIO_Pin_7;//TIM3的CH1，2
	GPIO_Structure_Init.GPIO_Speed = GPIO_Speed_50MHz;// 其实这个速度不需要填写，因为这里是读取数据，这个速度实际上是输出速度
	
	GPIO_Init(GPIOA,&GPIO_Structure_Init);//这里更改了，原本是PB
	
	TIM_TimeBaseInitTypeDef TIM_Structure_Init;
	TIM_Structure_Init.TIM_ClockDivision = TIM_CKD_DIV1;
	TIM_Structure_Init.TIM_CounterMode = TIM_CounterMode_Up;//向上计数
	TIM_Structure_Init.TIM_Period = 65535;//最大值
	TIM_Structure_Init.TIM_Prescaler = 0;//不分频
	TIM_Structure_Init.TIM_RepetitionCounter = 0;	
	TIM_TimeBaseInit(TIM3,&TIM_Structure_Init);
	
	TIM_EncoderInterfaceConfig(TIM3,TIM_EncoderMode_TI12,TIM_ICPolarity_Rising,TIM_ICPolarity_Rising);/*这里是用于配置编码器的，选择TI1
	和TI2都计次，设置两个相都为上升沿为有效电平，即不反相*/
	
	TIM_ICInitTypeDef TIMIC_Structure_Init;
	TIM_ICStructInit(&TIMIC_Structure_Init);
	TIMIC_Structure_Init.TIM_ICFilter = 10;//只需要配置一个滤波器就可以了，其他参数用默认配置
	TIM_ICInit(TIM3,&TIMIC_Structure_Init);//配置输入捕获初始化	
	//TIM_ClearFlag(TIM3,TIM_FLAG_Update);//先清除标志位在配置更新中断
	
	TIM_ITConfig(TIM3,TIM_IT_Update,ENABLE);//配置更新中断	
	TIM_SetCounter(TIM3,0);//设置初始计数值为0
	
	TIM_Cmd(TIM3,ENABLE);
}

int Read_Encoder_SPeed(int TIMx)//读取编码器计数数值,用于换算为速度
{
	int Value;
	switch(TIMx)
	{
		case 2:
		Value = (short)TIM_GetCounter(TIM2);
		TIM_SetCounter(TIM2,0);//归零
		break;
		case 4:
		Value = (short)TIM_GetCounter(TIM3);
		TIM_SetCounter(TIM3,0);	
		break;
		default:
		Value = 0;
	}
	return Value;
}
void TIM2_IRQHandler()
{
	if(TIM_GetITStatus(TIM2,TIM_IT_Update)==1)
	{
		TIM_ClearITPendingBit(TIM2,TIM_IT_Update);
	}
}
void TIM3_IRQHandler(void)
{
	if(TIM_GetITStatus(TIM3,TIM_IT_Update)==1)
	{
		TIM_ClearITPendingBit(TIM3,TIM_IT_Update);
	}
}
