/*
 * pid.c - 电机速度闭环 PID 控制器
 * 纯算法模块, 不直接操作任何引脚/寄存器
 * 算法: 位置式 PID + 输出斜率限制
 *       error    = target - measured
 *       integral = integral + error        (带限幅, 饱和时停止累积)
 *       out_raw  = feedforward + (KP*error + KI*integral + KD*(error-prevError)) / PID_SCALE
 *       out      = out_raw 限幅到 0~100, 再限制每周期变化不超过 PID_SLEW_STEP
 * 说明: 51 没有硬件浮点, 系数用整数放大 100 倍计算, 结果仍为整数占空比
 */

#include "board_config.h"
#include "pid.h"

#if (CAR_USE_PID)

/*
 * 函数: PID_Reset
 * 功能: 清除积分/误差状态, 并把输出设为初始占空比
 */
void PID_Reset(PID_State *pid, unsigned char initialOut)
{
	if (initialOut > 100)
	{
		initialOut = 100;
	}
	pid->integral = 0;
	pid->prevError = 0;
	pid->out = initialOut;
}

/*
 * 函数: PID_Update
 * 功能: 执行一次 PID 计算并返回限幅、限斜率后的占空比
 * 参数: pid         - PID 状态
 *       target      - 目标速度(脉冲/秒)
 *       measured    - 实测速度(脉冲/秒)
 *       feedforward - 前馈占空比(0~100)
 * 返回: PWM 占空比 0~100
 */
unsigned char PID_Update(PID_State *pid, int target, int measured, int feedforward)
{
	int error;
	int derivative;
	int nextIntegral;
	int rawOut;
	int out;
	unsigned char saturated;
	long correction;

	error = target - measured;
	derivative = error - pid->prevError;

	/* 先把本次误差累进积分, 并限幅 */
	nextIntegral = pid->integral + error;
	if (nextIntegral > PID_I_LIMIT)
	{
		nextIntegral = PID_I_LIMIT;
	}
	else if (nextIntegral < -PID_I_LIMIT)
	{
		nextIntegral = -PID_I_LIMIT;
	}

	correction = (long)PID_KP * error
	           + (long)PID_KI * nextIntegral
	           + (long)PID_KD * derivative;

	rawOut = (int)feedforward + (int)(correction / PID_SCALE);

	/* 输出限幅; 若已饱和且误差还会让输出继续饱和, 本周期不接受积分 */
	saturated = 0;
	if (rawOut > 100)
	{
		rawOut = 100;
		if (error > 0)
		{
			saturated = 1;
		}
	}
	else if (rawOut < 0)
	{
		rawOut = 0;
		if (error < 0)
		{
			saturated = 1;
		}
	}

	if (!saturated)
	{
		pid->integral = nextIntegral;
	}

	/* 斜率限制: 相对上一次实际输出, 每周期最多变 ±PID_SLEW_STEP% */
	out = (int)pid->out;
	if (rawOut > out + PID_SLEW_STEP)
	{
		out += PID_SLEW_STEP;
	}
	else if (rawOut < out - PID_SLEW_STEP)
	{
		out -= PID_SLEW_STEP;
	}
	else
	{
		out = rawOut;
	}

	if (out > 100)
	{
		out = 100;
	}
	else if (out < 0)
	{
		out = 0;
	}

	pid->prevError = error;
	pid->out = (unsigned char)out;

	return pid->out;
}

#endif
