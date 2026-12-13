#ifndef __PID_H
#define __PID_H

#include "stm32f10x.h"

/* ============================================================
   实验开关（W5 的三个阶段全靠它们切换）
   PID_ANTI_WINDUP = 0 ：不做抗饱和（能看到积分饱和把启动拖垮）
   PID_ANTI_WINDUP = 1 ：积分限幅 + 输出饱和时停止积分（正式版）
   PID_USE_FF      = 0 ：纯反馈（计划要求）
   PID_USE_FF      = 1 ：叠加标定前馈（Duty = 目标/3.385），可选加分项
   ============================================================ */
#define PID_ANTI_WINDUP     1
#define PID_USE_FF          0

/* W4 标定实测开环增益：旧口径 0.677 示值rpm/%，换算到真实输出轴转速
   = 0.677 × 5 = 3.385 rpm/%（2026-11-24 修正转速单位后同步更新） */
#define PID_GAIN_CALIB      3.385f

void  PID_Init(float Kp, float Ki, float Kd);
void  PID_SetTunings(float Kp, float Ki, float Kd);
void  PID_SetTarget(float Target);
void  PID_Reset(void);

/* 输入：实测转速(rpm)、距上次调用的时间(s)；返回：占空比 -100~100 */
int8_t PID_Update(float Actual, float T);

float PID_GetP(void);
float PID_GetI(void);
float PID_GetOut(void);
float PID_GetTarget(void);

#endif
