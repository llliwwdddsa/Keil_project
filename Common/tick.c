/*
 * tick.c - 1ms 系统时基
 * 硬件: AT89C52 的 Timer2, 16 位自动重装模式
 * 参数: 11.0592MHz 晶振, 12T 模式, 1 个计数约 1.085us
 *       1ms 需要约 922 个计数, 重装值 = 65536 - 922 = 64614 = 0xFC66
 * 说明: 只用于蓝牙通信超时计时, 不参与电机控制
 */

#include <REGX52.H>
#include "tick.h"

#define TICK_RELOAD_H   0xFC
#define TICK_RELOAD_L   0x66

static volatile unsigned int s_ms = 0;

/*
 * 函数: Tick_Init
 * 功能: 配置 Timer2 为 1ms 中断, 启动时基
 */
void Tick_Init(void)
{
	s_ms = 0;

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
 * 说明: 关闭总中断再读, 防止 16 位数据读到一半被中断改写
 */
unsigned int Tick_GetMs(void)
{
	unsigned int ms;

	EA = 0;
	ms = s_ms;
	EA = 1;

	return ms;
}

/*
 * 函数: T2_ISR
 * 功能: Timer2 1ms 中断, 毫秒计数加一
 */
void T2_ISR(void) interrupt 5
{
	TF2 = 0;                        /* Timer2 溢出标志需软件清零 */
	s_ms++;
}
