#include "control.h"
/*要求：实现MPU6050中断函数和PID控制，其中速度环和直立环构成串级PID，速度环为PD，直立环为PI，速度环输出为直立环输入最后二者推导出来的
电机输出（PWM值），综合以上可得出
1：速度环输入：1.给定速度（期望速度）。2.速度反馈（通过读取编码器可得）。
   输出：角度值（直立环的期望速度输入）
   （这里解释一下为什么速度环输出能作为直立环输入：因为通过参数的设定，如果调整（或者说是试出来）到了正确参数，那么速度环输出的数值就是能让
   自身速度达到并稳定在期望速度的角度值，也就是期望角度，另外，这个期望角度是以小车机械中值角度为基准的）
   （同时也是在说，如果在机械中值并不为0的情况下小车要静止不动，那么直立环输入的期望角度需要等于机械中值，这样两者的偏差就是0，所以在直立环输入的参数“给定角度”中，参数不只是
   速度环输出，而是速度环输出加上机械中值，因为这样才是它真正的平衡位置）

2：直立环输入：1.给定角度（速度环输出）。2.角度反馈（读取MPU6050）
   输出：PWM（直接控制小车）
   
3：最终列出计算式子为Kp1*真实角度+ Kd*角度偏差的微分-Kp1* [Kp2*编码器偏差- Ki *编码器偏差的积分]*/

/*直立环调试方式：直立环kp，首先要确保极性正确，当小车前倾的时候轮子向前转，向后倾的时候轮子向后转，然后不断调大kp值，直到小车平稳状态下出现低频
大幅度震动，这个时候我们再引入微分项kd来减少震荡，kd的极性同样也要先确定，先将kp设置为0，之后不断增大kd值，直到出现高频震荡，此处给出两个值的
参照kp=-400，kd=-1.1，但是最后这些值都要乘0.6，因为根据经验，这两个值都是能取到的最大值，乘以0.6可能直立效果会减弱，但是之后会调整速度环*/

/*速度环调整方式：根据经验速度环ki=1/200kp，所以我们只需要调整kp即可，极性检验方面，用手轻微转动一个轮子，如果另一个轮子反方向转动说明极性错误，
因为这属于负反馈，当我们转动车轮时，编码器读取到的数据是我们在朝一个方向转动，如果是正反馈，就应该让另一个轮子也加速朝这个方向转动，
我们这个速度环是用来调节速度大小的，，所以要正反馈，不断加速，直到达到电机所能达到的最大速度，在调节极性的时候应该先把直立环部分注释掉，
调大小的时候再引入，另外最好把转向环也注释掉，确定好极性之后就不断增大kp,ki的值，直到小车能保持平衡，这里给出参照kp=0.25，ki=0.00125*/

/*转向环调节：目前定的是-0.8，测量极性的方法：拿起小车向左转，如果小车车轮转动趋势与转向相反（负反馈，左轮转的慢或者向后转，右轮转的快），说明正确
不断增加大小，直到小车走直线效果好，没有偏航，并且没有太大抖动*/
//需要调整的参数会做标志

//float Pitch,Roll,Yaw;//角度
//short gyrox,gyroy,gyroz;//角速度
//short aacx,aacy,aacz;//加速度//这些在main函数声明
int Encoder_Left,Encoder_Right;
float Med_Angle=-3.6;/*机械中值？？？？？？？？？？？？？？？？？？？？？？？？？？？？？？（不一定为0，有可能安装的时候有偏移，如果设置为0，
可能到时候达到稳定状态时，小车不是正着的，有一点点偏差）*/
int Vertical_Out,Velocity_Out,Turn_Out;//保存三个函数的输出
float Vertical_Kp=-620*0.6;//-400
float Vertical_Kd=-1.25*0.6;//-1.2*0.7;//直立环用到的系数？？？？？？？？？？？？？？？？？？？？？？？？？？？？？？？？？？？
float Velocity_Kp=-0.66;//-1.25;
float Velocity_Ki=-0.0033;//-0.00625;//速度环用到的系数？？？？？？？？？？？？？？？？？？？？？？？？？？？？？？？？？？？？？
float Turn_Kd = 0;
float Turn_Kp = -1;//转向环参数？？？？？？？？？？？？？？？？？？？？？？？？？？？？？？？？？？？？？？？？？？
//int MOTO1,MOTO2;//左右电机的输出
int Vertical(float Med,float Angle,float gyro_Y);
int Velocity(int target,int encoder_left,int encoder_right);
int Turn(int gyro_Z,int RC);
int Target_Speed = 0;//期望前后速度，默认为0
int Turn_Speed = 0;//期望转向速度，默认为0
int t;



void EXTI9_5_IRQHandler(void)//中断函数，当MPU6050采集到一次数据后自动触发中断计算并保存数据
{	
		if(PBin(5) == 0)//检测一下，因为PB5默认是上拉输入，当触发中断时是下降沿，此时PB5应该是输入低电平
		{
			EXTI_ClearITPendingBit(EXTI_Line5);	//清除标志位
			int PWM_Out;
			//1:采集编码器数据和MPU6050信息
			Encoder_Left = -Read_Encoder_SPeed(2);//电机是相对安装的，所以读取数据时要对其中一个极性求反，也就是更换有效电平，所以加了一个负号
			Encoder_Right = Read_Encoder_SPeed(4);
			
			mpu_dmp_get_data(&Pitch,&Roll,&Yaw);//角度
			MPU_Get_Gyroscope(&gyrox,&gyroy,&gyroz);//角速度
			MPU_Get_Accelerometer(&aacx,&aacy,&aacz);//加速度
			//前后移动速度
			if(Fore == 0&&Back ==0)
			{
				while(Target_Speed>1)
				{
					Target_Speed--;
				}
				while(Target_Speed<-1)
				{
					Target_Speed++;
				}
			Target_Speed = 0;
			}//如果接受到的数据没有操纵前后移动，那么期望速度就是0，并且直接把前面的速度积累归零了
			if(Fore == 1)Target_Speed --;//如果之前接收到了向前的指令，期望速度就不断自减，具体是自增还是自减需要看电机转向??????????????????????????????????
			if(Back == 1)Target_Speed ++;//如果接收到了向后的指令，期望速度就自增???????????????????????????????????????????????
			Target_Speed = Target_Speed>Speed_MAXFB?Speed_MAXFB:(Target_Speed<-Speed_MAXFB?(-Speed_MAXFB):Target_Speed);//限制速度最大最小值
			
			//左右移动速度
			if(Left == 0&&Right == 0)Turn_Speed=0;//如果接受到的数据没有操纵左右移动，那么期望速度就是0，并且直接把前面的速度积累归零了
			if(Left == 1)Turn_Speed+=30;//左转，具体还是要看电机安装??????????????????????????????????????
			if(Right == 1)Turn_Speed-=30;//右转????????????????????????????????
			Turn_Speed = Turn_Speed>Speed_MAXLR?Speed_MAXLR:(Turn_Speed<-Speed_MAXLR?(-Speed_MAXLR):Turn_Speed);//限制速度最大最小值
			
			if(Left == 0&&Right == 0)Turn_Kd = -0.3; //转向约束需要在转向的时候解除，在走直线的时候开启???????????????????????????????????
			if((Left == 1)||(Right == 1))Turn_Kd = 0;
			//2:将数据压入闭环控制，计算出控制输出量
			
			Velocity_Out = Velocity(Target_Speed,Encoder_Left,Encoder_Right);//速度环！！！！！！！！！！！！！！！！！！
			Vertical_Out = Vertical(Velocity_Out + Med_Angle,Roll,gyrox);//直立环！！！！！！！！！！！！！！！！
			/*这些填入的角度和角速度具体是要看MPU6050是怎么安装的，如果就是正着安装，那么参数就是这样，
			如果侧着或者倒着安装，参数就要变成别的角度和角速度*/			
			Turn_Out = Turn(gyroz,Turn_Speed);//转向环！！！！！！！！！！！！！！！！！！！！！！！！！！！！
			
			PWM_Out = Vertical_Out;//最终输出的PWM就是直立环输出
			
			//3:把输出量加载到电机
			MOTO1 = PWM_Out-Turn_Out;
			MOTO2 = PWM_Out+Turn_Out;//这里之所以一个加一个减是因为转向的实现是一个轮子转的慢，另一个轮子转的快
			Limit(&MOTO1,&MOTO2);//限一下幅
			Load(MOTO1,MOTO2);//加载到电机
			//Load(0,0);
			//TIM_SetCompare1(TIM1,2000);
			//TIM_SetCompare4(TIM1,2000);
			Stop(&Roll,&Med_Angle);//当偏差过大时，停止电机
		}	
}
//直立环PD：Kp*Ek+Kd*Ek_D
int Vertical(float Expect_Angle,float Angle,float gyro_Y)//参数分别期望角度，真实角度(俯仰角)，Y轴角速度
{
	int PWM_Out;

	PWM_Out = Vertical_Kp*(Angle - Expect_Angle) + Vertical_Kd*(gyro_Y - 0);
	
	return PWM_Out;
}
//速度环PI：Kp*Ek+Ki*Ek_S
int Velocity(int target,int encoder_left,int encoder_right)//参数为期望速度和两个电机编码器的值，用来当作反馈速度
{
	float a = 0.8;//滤波系数可以调整？？？？？？？？？？？？？？？？？？？？？？？？？？？？
	static int PWM_Out,Encoder_Err,Encoder_S,ENC_Low_Out_Last,ENC_Low_Out;//分别为输出和误差，以及误差积分，后面两个是滤波结果，这里要加上静态声明，因为我们要保存这个数值供下一次使用
	
	Encoder_Err = 2*(encoder_left)-target;/*这里是计算速度偏差，我们的期望速度是target，这里把两个值都用上了，
	但是没有除以2求它们的平均值，因为两个值可能不一样，如果求平均值会产生舍去误差，之后将系数缩小一下就可以了*/
	
	//接下来这一段代码是进行低通滤波，减少速度环误差对于直立环的干扰，因为直立环是主，速度环是辅，所以我们要减少速度环的过高突变输出对于直立环的影响
	ENC_Low_Out = (1-a)*Encoder_Err + a*ENC_Low_Out_Last;
	ENC_Low_Out_Last = ENC_Low_Out;//把本次的输出结果再次放入ENC_Low_Out_Last中，供下一次滤波使用
	//低通滤波的原理是：本次滤波输出=（1-a）*Encoder_Err + a*上一次低通滤波的输出
	
	Encoder_S+=ENC_Low_Out;//对速度偏差进行积分，积分出位移
	if(Encoder_S > 10000)
		Encoder_S = 10000;
	if(Encoder_S < -10000)
		Encoder_S = -10000;//对积分的值限幅，防止积分久了饱和
	
	if(stop==1)Encoder_S = 0,stop = 0;//出现问题的时候清零积分项，相当于重置
	t = ENC_Low_Out;
	
	PWM_Out = Velocity_Kp*ENC_Low_Out+Velocity_Ki*Encoder_S;
	
	return PWM_Out;
}
int Turn(int gyro_Z,int RC)//转向环：第一个参数为小车Z轴角速度它的作用是在转向时对转向进行约束，防止小车走直线的时候偏航，另一个参数为遥控转向的数据
{
	int PWM_Out;
	//这不是一个严格的PD控制器，Turn_Kd是用来约束小车走直线的，Kp是用来使小车转向的
	PWM_Out = Turn_Kd*gyro_Z + Turn_Kp*RC;
	return PWM_Out;
}
