#include "usart.h"
int Fore,Back,Left,Right;
int Text;
void Usart3_SendData(char data);
void Usart3_SendString(char* String);
void uart3_init(u32 bound)	
{
	//GPIO端口设置
	GPIO_InitTypeDef GPIO_InitStructure;
	USART_InitTypeDef USART_InitStructure;
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3,ENABLE);
	//USART3_TX   PB.10
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
	GPIO_Init(GPIOB, &GPIO_InitStructure);
	//USART3_RX	  PB.11
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_11;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
	GPIO_Init(GPIOB, &GPIO_InitStructure);  
	//USART 初始化设置
	USART_InitStructure.USART_BaudRate = bound;//一般设置为9600这里设置为115200;
	USART_InitStructure.USART_WordLength = USART_WordLength_8b;//一字节8位，无校验位
	USART_InitStructure.USART_StopBits = USART_StopBits_1;//一位停止位
	USART_InitStructure.USART_Parity = USART_Parity_No;
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
	USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;//收发模式
	USART_Init(USART3, &USART_InitStructure);
	
	USART_ITConfig(USART3, USART_IT_RXNE, ENABLE);//开启中断，RXNE标志中断，即接收到信号中断
	USART_Cmd(USART3, ENABLE);                    //使能串口 
}

void USART3_IRQHandler(void) //这个中断函数配置了接收到不同信息时，小车的动作 
{
	int Bluetooth_Data;
	if(USART_GetITStatus(USART3,USART_IT_RXNE)!=RESET)//如果接受到RXNE触发的中断
	{
		Bluetooth_Data = USART_ReceiveData(USART3);
		if(Bluetooth_Data == 48)//刹车
		{
			Fore=0,Back=0,Left=0,Right=0;
		}
		else if(Bluetooth_Data ==49)//前进
		{
			Fore=1,Back=0,Left=0,Right=0;
		}
		else if(Bluetooth_Data == 53)//后退
		{
			Fore=0,Back=1,Left=0,Right=0;
		}
		else if(Bluetooth_Data == 51)//向左
		{
			Fore=0,Back=0,Left=1,Right=0;
		}
		else if(Bluetooth_Data == 55)//向右
		{
			Fore=0,Back=0,Left=0,Right=1;
		}
		else                     //如果什么也不是也是刹车
		{
			Fore=0,Back=0,Left=0,Right=0;
		}
		Text = Bluetooth_Data;
	}
}
void Usart3_SendData(char data)
{
	USART_SendData(USART3,data);
	while(USART_GetFlagStatus(USART3,USART_FLAG_TC)!=1);//如果发送没有结束就一直循环
}
void Usart3_SendString(char* String)
{
	int len,i;
	len = strlen(String);
	for(i=0;i<len;i++)
	{
		Usart3_SendData(String[i]);
	}
}
