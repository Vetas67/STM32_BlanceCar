#include "sys.h" // Device header
/*该程序为平衡小车，原理：使用了两个闭环控制：速度环和直立环，当小车有前倾的趋势时，会对速度环产生正反馈，轮子加速，使小车恢复平衡*/
int MOTO1,MOTO2;
int PWM_MAX=7000,PWM_MIN=-7000;
float Pitch,Roll,Yaw;//角度
short gyrox,gyroy,gyroz;//角速度
short aacx,aacy,aacz;//加速度
extern int Encoder_Left,Encoder_Right;//编码器数值
extern int t;
int main(void)
{	
	delay_init();
	NVIC_Config();	
	uart1_init(115200);//初始化串口通信，参数是波特率
	uart3_init(9600);
	Usart3_SendString("AT+NAMEMBT\r\n");//更改蓝牙名字，传递的字符串是一个指令，要按照格式写
	
	OLED_Init();
	OLED_Clear();
	
	MPU_Init();//初始化MPU
	mpu_dmp_init();//初始化DMP解1算
	MPU6050Exti_Init();//初始化MPU中断
	
	Encoder_Init_TIM2();//初始化两个电机编码器
	Encoder_Init_TIM4();
		
	Motor_Init();//初始化电机
	PWM_InitTIM1(0,7199);//初始化PWM输出，一分频，重装载值7200
	while(1)
	{
	OLED_Float(2,0,Roll,3);//显示倾斜角
		//OLED_Float(1,0,(float)Text,3);
	OLED_Float(1,0,Encoder_Left*3,3);//显示编码器数值
		//OLED_ShowString(2,0,"v:",2);
		//OLED_Float(1,0,v,3);
	OLED_Float(4,0,TIM_GetCapture4(TIM1),3);
	OLED_Float(3,0,(double)t,5);
	    
	
	}
return 0;
}
