#include "PID.h"

/* ---------------- 内部状态 ---------------- */
static float Kp = 1.2f;         /* 占空比 / rpm */
static float Ki = 0.30f;        /* 占空比 / (rpm·s) */
static float Kd = 0.0f;         /* 本周不用 D */

static float Target;            /* 目标转速 rpm */
static float Integral;          /* 积分项，单位已经是“占空比” */
static float LastActual;        /* 上次实测值，给 D 用（本周恒 0） */
static float OutLast;           /* 上次输出 */

#define PID_OUT_MAX     100.0f  /* 占空比上限 */
#define PID_INT_MAX     100.0f  /* 积分项限幅：150rpm 稳态需约 48%、200rpm 需约 62%，
                                   原 40 会被顶死（实测示值 30rpm 卡 27、40rpm 卡 31）。
                                   提到 100 后由条件积分防饱和，放心放开 */

/* 初始化：设定增益并清零内部状态 */
void PID_Init(float kp, float ki, float kd)
{
	PID_SetTunings(kp, ki, kd);
	Target = 0;
	PID_Reset();
}

void PID_SetTunings(float kp, float ki, float kd)
{
	Kp = kp;
	Ki = ki;
	Kd = kd;
}

void PID_SetTarget(float target)
{
	Target = target;
}

void PID_Reset(void)
{
	Integral   = 0;
	LastActual = 0;
	OutLast    = 0;
}

/* ------------------------------------------------------------
   PID_Update：核心一步，每 100ms 调一次
   e   = 目标 - 实测
   输出 u = Kp*e + I + 前馈（本周 D=0）
   ------------------------------------------------------------ */
int8_t PID_Update(float Actual, float T)
{
	float Err = Target - Actual;
	float P   = Kp * Err;
	float I   = Integral + Ki * Err * T;   /* 先试着积分一步 */
	float D   = 0.0f;
	float Out;

	/* ① 积分项硬限幅：无论跑多久，积分最多只能贡献 ±40% 占空比 */
	if(I >  PID_INT_MAX) { I =  PID_INT_MAX; }
	if(I < -PID_INT_MAX) { I = -PID_INT_MAX; }

	/* 微分项：对“实测值”求导（不是对误差），设定值突变时不会打出一记冲击。
	   本周 Kd=0，这行恒返回 0，留着是为了后面做位置环时直接开增益 */
	if(T > 0.0f) { D = Kd * (Actual - LastActual) / T; }

	Out = P + I + D;

#if PID_USE_FF
	/* 可选：前馈直接用标定增益，目标 30rpm 时代入 30/0.677 ≈ 44% */
	Out += Target / PID_GAIN_CALIB;
#endif

	/* ② 输出限幅 + 条件积分（抗饱和的另一半）：
	      输出已经顶到天花板、误差还在往同一方向推时，撤回这一步积分，
	      避免“退饱和时积分要慢慢卸”的滞后 */
	if(Out > PID_OUT_MAX)
	{
		Out = PID_OUT_MAX;
#if PID_ANTI_WINDUP
		if(Err > 0) { I = Integral; }
#endif
	}
	else if(Out < -PID_OUT_MAX)
	{
		Out = -PID_OUT_MAX;
#if PID_ANTI_WINDUP
		if(Err < 0) { I = Integral; }
#endif
	}

	Integral   = I;
	LastActual = Actual;
	OutLast    = Out;

	/* 四舍五入后转成 Motor_SetSpeed 要的类型 */
	if(Out >= 0) { return (int8_t)(Out + 0.5f); }
	return (int8_t)(Out - 0.5f);
}

float PID_GetP(void)      { return Kp * (Target - LastActual); }
float PID_GetI(void)      { return Integral; }
float PID_GetOut(void)    { return OutLast; }
float PID_GetTarget(void) { return Target; }
