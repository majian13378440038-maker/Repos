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

/* ============================================================
   W4 开环标定开关
   1 = 上电自动扫描 PWM 0~100% 与 -10~-100%，串口输出 CSV（电机必须架空！）
   0 = 正常运行（按键调速）
   ============================================================ */
#define CALIB_MODE      1

/* 等一个 100ms 窗口，返回该窗口的 rpm（消费型读取） */
static int32_t Calib_ReadRpm(void)
{
	int32_t Rpm;
	while(Flag50<2);                                    // 等 Flag50 攒够 2 拍(100ms)
	Rpm = (int32_t)Count50 * 1200 / (1320 * Flag50);    // 同主循环公式
	Count50 = 0;
	Flag50 = 0;
	return Rpm;
}

/* 标定表：每个占空比稳定 2s，再采 1s(10 个窗口)取平均 */
static void Calibrate(void)
{
	int8_t d;
	int32_t Sum;
	uint8_t i;

	OLED_Clear();
	OLED_ShowString(1,1,"CALIBRATING");
	printf("duty,rpm\r\n");                             // CSV 表头

	for(d=0; d<=100; d+=10)                             // 正向 11 点
	{
		Motor_SetSpeed(d);
		OLED_ShowSignedNum(3,1,d,4);
		Delay_ms(2000);                                 // 等转速稳定
		Count50=0; Flag50=0;                            // 丢掉稳定前的窗口
		Sum=0;
		for(i=0;i<10;i++) { Sum += Calib_ReadRpm(); }
		printf("%d,%d\r\n",(int)d,(int)(Sum/10));
		OLED_ShowSignedNum(4,1,(int)(Sum/10),5);
	}

	for(d=-10; d>=-100; d-=10)                          // 反向 10 点
	{
		Motor_SetSpeed(d);
		OLED_ShowSignedNum(3,1,d,4);
		Delay_ms(2000);
		Count50=0; Flag50=0;
		Sum=0;
		for(i=0;i<10;i++) { Sum += Calib_ReadRpm(); }
		printf("%d,%d\r\n",(int)d,(int)(Sum/10));
		OLED_ShowSignedNum(4,1,(int)(Sum/10),5);
	}

	Motor_SetSpeed(0);                                  // 收尾：停车
	printf("DONE\r\n");
	OLED_ShowString(1,1,"CALIB DONE  ");
}

int main(void)
{
	int32_t Rpm;
	int8_t Duty = (CALIB_MODE ? 0 : 50);   // 标定模式下从 0 起步，正常模式默认 50%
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

	if(CALIB_MODE)
	{
		Calibrate();            // 标定一次约 70 秒，结束时会停车
	}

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
