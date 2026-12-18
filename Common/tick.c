/*
 * tick.c - 1ms 系统时基
 * 硬件: AT89C52 的 Timer2, 16 位自动重装模式
 * 参数: 11.0592MHz 晶振, 12T 模式, 1 个计数约 1.085us
 *       1ms 需要约 922 个计数, 重装值 = 65536 - 922 = 64614 = 0xFC66
 * 说明: 用于蓝牙超时、测速周期测量(以及可选的 PID 周期)
 */

#include <REGX52.H>
#include "tick.h"

#define TICK_RELOAD_H   0xFC
#define TICK_RELOAD_L   0x66

volatile unsigned int g_tickMs = 0;    /* 中断内可直接读取(与外部中断同级, 不会被打断) */

/*
 * 函数: Tick_Init
 * 功能: 配置 Timer2 为 1ms 中断, 启动时基
 */
void Tick_Init(void)
{
	g_tickMs = 0;

	T2CON = 0x00;                   /* 16 位自动重装, 内部定时 */
	RCAP2H = TICK_RELOAD_H;
	RCAP2L = TICK_RELOAD_L;
	TH2 = TICK_RELOAD_H;
	TL2 = TICK_RELOAD_L;

	ET2 = 1;
	EA = 1;
	TR2 = 1;
}

/*
 * 函数: Tick_GetMs
 * 功能: 读取当前毫秒计数
 * 说明: 关闭总中断再读, 防止 16 位数据读到一半被中断改写;
 *       结束后恢复原 EA 状态, 避免在中断里调用时误开总中断
 */
unsigned int Tick_GetMs(void)
{
	unsigned int ms;
	unsigned char ea;

	ea = EA;                        /* 保存原中断状态 */
	EA = 0;
	ms = g_tickMs;
	EA = ea;

	return ms;
}

/*
 * 函数: T2_ISR
 * 功能: Timer2 1ms 中断, 毫秒计数加一
 */
void T2_ISR(void) interrupt 5
{
	TF2 = 0;                        /* Timer2 溢出标志需软件清零 */
	g_tickMs++;
}
