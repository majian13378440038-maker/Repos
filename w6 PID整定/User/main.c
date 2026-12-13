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
   W6 PID 整定（在 W5 基础上做参数矩阵实验）
   按键：PB1 目标 +50 rpm，PB11 目标 -50 rpm（范围 -200~200）
   串口：每 20ms 一行  target,actual,out   （CSV，可直接画阶跃响应）

   【整定流程】每次实验只改下面三个宏 → 编译烧录 → 录 90 秒 CSV
   （文件名建议 run_<标签>.csv，如 run_kp015.csv），跑完一组改下一组。
   四组参数跑完用 w6_compare.py 一次性出对比表和对比图。

   单位说明（2026-11-24 修正，W5 已验证）：
   本工程 Rpm 为「输出轴真实转速」。编码器 11 线 × 4 倍频 × 30 减速比
   = 1320 计数/输出轴圈。结算窗口 = Tick10 × 10ms，故
       Rpm = Cnt × 6000 / (1320 × Tick10)
   ============================================================ */

/* ---- 整定参数（每次实验只改这里，其余冻结） ---- */
#define TUNE_KP         0.24f   /* 占空比/rpm。基准 0.24 = W4 开环增益 3.385 的倒数再留余量 */
#define TUNE_KI         0.30f   /* 每拍积分增益。基准 0.30 */
#define TUNE_FF         0       /* 0=纯反馈；1=叠加标定前馈（对比实验用） */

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

	/* 增益来自顶部整定宏，D=0（速度环不用 D） */
	PID_Init(TUNE_KP, TUNE_KI, 0.0f);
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
