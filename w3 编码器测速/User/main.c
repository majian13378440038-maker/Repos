#include "stm32f10x.h"                  // Device header
#include "Delay.h"
#include "OLED.h"
#include "Timer.h"
#include "Encoder.h"
#include "Serial.h"
#include "Motor.h"
#include "Key.h"
#include <stdio.h>

/* 中断与主循环共享的变量，必须加 volatile */
volatile int16_t Speed;         // 每 10ms 的计数差
volatile int32_t Count50;       // 50ms 窗口内累计的计数
volatile uint8_t Flag50;        // 50ms 窗口到齐标志

int main(void)
{
	int32_t Rpm;
	int8_t Duty = 50;           // 上电默认 50% 占空比
	uint8_t KeyNum;

	OLED_Init();
	Timer_Init();
	Encoder_Init();
	Serial_Init();
	Motor_Init();
	Key_Init();

	OLED_ShowString(1,1,"Speed:");
	OLED_ShowString(2,1,"RPM:");
	OLED_ShowString(3,1,"Duty:");

	Motor_SetSpeed(Duty);

	while(1)
	{
		/* 按键调速：1 号键(PB1) 加 10%，2 号键(PB11) 减 10% */
		KeyNum = Key_GetNum();
		if(KeyNum==1)
		{
			Duty+=10;
			if(Duty>100) { Duty=100; }
			Motor_SetSpeed(Duty);
		}
		if(KeyNum==2)
		{
			Duty-=10;
			if(Duty<-100) { Duty=-100; }
			Motor_SetSpeed(Duty);
		}

		OLED_ShowSignedNum(3,7,Duty,4);

		if(Flag50>=2)                   // 每 100ms(10 拍)结算一次
		{
			/* rpm = 计数 x 1200 / 1320 / 窗口数
			   1320 = 11线 x 4倍频 x 减速比30 （输出轴转一圈的计数）
			   50ms 一个窗口 -> 每分钟 1200 个窗口
			   分母用 Flag50 的实际值：主循环偶尔超时积压 2 拍时，
			   计数也是 2 个窗口的量，按真实时间归一，读数才不会跳变 */
			Rpm = (int32_t)Count50 * 1200 / (1320 * Flag50);
			Count50 = 0;
			Flag50 = 0;

			OLED_ShowSignedNum(1,7,Speed,5);
			OLED_ShowSignedNum(2,7,Rpm,5);

			printf("%d\r\n",(int)Rpm);  // 串口输出，供电脑画曲线
		}
	}
}

void TIM4_IRQHandler(void)
{
	if(TIM_GetITStatus(TIM4,TIM_IT_Update)==SET)
	{
		Speed=Encoder_Get();            // 读走并清零 10ms 计数差
		Count50+=Speed;                 // 攒进 50ms 窗口
		Flag50++;                       // 攒满 5 拍(50ms)置标志
		TIM_ClearITPendingBit(TIM4,TIM_IT_Update);
	}
}
