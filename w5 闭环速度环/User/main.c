#include "stm32f10x.h"                  // Device header
#include "Delay.h"
#include "OLED.h"
#include "Timer.h"
#include "Encoder.h"
#include "Serial.h"
#include "Motor.h"
#include "Key.h"
#include "PID.h"
#include <stdio.h>

/* 中断与主循环共享的变量，必须加 volatile */
volatile int16_t Speed;         // 每 10ms 的计数差
volatile int32_t CntSum;        // 结算窗口内累计的计数
volatile uint8_t Tick10;        // 自上次结算以来经过的 10ms 拍数（一格 = 10ms）

/* ============================================================
   W5 闭环速度环
   按键：PB1 目标 +50 rpm，PB11 目标 -50 rpm（范围 -200~200）
   串口：每 20ms 一行  target,actual,out   （CSV，可直接画阶跃响应）

   单位说明（2026-11-24 修正）：
   本工程 Rpm 为「输出轴真实转速」。编码器 11 线 × 4 倍频 × 30 减速比
   = 1320 计数/输出轴圈。结算窗口 = Tick10 × 10ms，故
       Rpm = Cnt / 1320 / (Tick10 × 0.01) × 60 = Cnt × 6000 / (1320 × Tick10)
   旧版把 Tick10 当 50ms 格子（÷1200），导致显示值为真实值的 1/5，
   目标 20/30/40 实际跑的是 100/150/200 rpm，已一并修正。
   ============================================================ */

#define TARGET_STEP     50      /* 每次按键改变的目标转速 rpm */
#define TARGET_MAX      200     /* 目标上限：200rpm 约需 62% 占空比，满载约 327rpm */

int main(void)
{
	int32_t Rpm;
	int8_t  Out;
	float   Target = 100.0f;    /* 上电先跑 100 rpm（约 33% 占空比），按键可改 */
	uint8_t KeyNum;

	OLED_Init();
	Timer_Init();
	Encoder_Init();
	Serial_Init();
	Motor_Init();
	Key_Init();

	/* Kp=0.24 占空比/rpm（=旧 1.2 的五分之一，因误差量纲放大 5 倍），
	   Ki=0.30 不变（Ki×e×T 的乘积恰好等效），D=0（本周不加） */
	PID_Init(0.24f, 0.30f, 0.0f);
	PID_SetTarget(Target);

	OLED_ShowString(1,1,"RPM:");
	OLED_ShowString(2,1,"Tgt:");
	OLED_ShowString(3,1,"Out:");
	OLED_ShowString(4,1,"Err:");

	while(1)
	{
		/* ---- 按键改目标转速 ---- */
		KeyNum = Key_GetNum();
		if(KeyNum==1)
		{
			Target += TARGET_STEP;
			if(Target > TARGET_MAX) { Target = TARGET_MAX; }
			PID_SetTarget(Target);
		}
		if(KeyNum==2)
		{
			Target -= TARGET_STEP;
			if(Target < -TARGET_MAX) { Target = -TARGET_MAX; }
			PID_SetTarget(Target);
		}

		/* ---- 每 20ms：测速 -> PID -> 输出 ---- */
		if(Tick10>=2)
		{
			/* 按真实经过的 10ms 拍数归一，得到本轮平均转速（输出轴 rpm） */
			Rpm = (int32_t)CntSum * 6000 / (1320 * Tick10);

			/* 时间也按实际窗口数给：Tick10 格 × 10ms */
			Out = PID_Update((float)Rpm, 0.01f * Tick10);

			Motor_SetSpeed(Out);        // 闭环输出给电机

			CntSum = 0;
			Tick10 = 0;

			OLED_ShowSignedNum(1,5,Rpm,5);
			OLED_ShowSignedNum(2,5,(int32_t)Target,5);
			OLED_ShowSignedNum(3,5,Out,5);
			OLED_ShowSignedNum(4,5,(int32_t)(Target - Rpm),5);

			/* CSV：目标,实测,输出 —— 画阶跃响应用的原始数据 */
			printf("%d,%d,%d\r\n",(int)Target,(int)Rpm,(int)Out);
		}
	}
}

void TIM4_IRQHandler(void)
{
	if(TIM_GetITStatus(TIM4,TIM_IT_Update)==SET)
	{
		Speed=Encoder_Get();            // 读走并清零 10ms 计数差
		CntSum+=Speed;                  // 攒进结算窗口
		Tick10++;                       // 一格 = 10ms，主循环攒够 2 格结算
		TIM_ClearITPendingBit(TIM4,TIM_IT_Update);
	}
}
