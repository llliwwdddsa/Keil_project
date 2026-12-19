/*
 * ultrasonic.c - HC-SR04 超声波测距驱动(非阻塞)
 * 硬件: Trig = P2.1, Echo = P2.0(见 board_config.h)
 * 计时: Timer0 每 100us 执行 ULTRASONIC_ISR_TICK_100US(), 当 Echo 为高且
 *       g_echoTiming=1 时 g_echoTicks 加一; 主循环只做轮询, 不忙等
 * 距离: 距离 = Echo高电平时间 * 0.017cm/us = ticks * 100us * 0.017 = ticks*1.7cm
 *       整数公式 cm = ticks * 50 / 29
 * 流程: Start: 检查空闲/Echo低/间隔>=60ms -> 发 13us 触发脉冲 -> 开计数
 *       Poll:  看 Echo 是否已结束(或计数满 16ms 超时) -> 算好写入 cm 返回 1;
 *              等上升沿超过 5ms 也算失败返回 255, 避免模块未接时一直忙
 */

#include <REGX52.H>
#include <intrins.h>
#include "board_config.h"
#include "ultrasonic.h"
#include "tick.h"

/* 与 Timer0_ISR 共享(声明见 ultrasonic.h) */
volatile unsigned char g_echoTiming = 0;
volatile unsigned char g_echoTicks = 0;

static unsigned char s_busy = 0;            /* 1=正在测一次 */
static unsigned char s_echoSeen = 0;        /* 1=本次已看到 Echo 高电平 */
static unsigned char s_triggered = 0;       /* 1=曾经触发过(用于间隔判断) */
static unsigned int  s_startMs = 0;         /* 本次触发时刻(ms) */
static unsigned int  s_lastTriggerMs = 0;   /* 上次触发时刻(ms) */

/*
 * 函数: Ultrasonic_Init
 * 功能: 初始化超声波引脚与内部状态
 */
void Ultrasonic_Init(void)
{
	ULTRASONIC_TRIG = 0;
	ULTRASONIC_ECHO = 1;            /* 准双向口作输入先写 1 */
	g_echoTiming = 0;
	g_echoTicks = 0;
	s_busy = 0;
	s_echoSeen = 0;
	s_triggered = 0;
	s_startMs = 0;
	s_lastTriggerMs = 0;
}

/*
 * 函数: Ultrasonic_Start
 * 功能: 开始一次非阻塞测距: 发 >=10us 触发脉冲并打开 Echo 计数
 * 返回: 1=已启动; 0=忙 / Echo残留高 / 距上次触发不足 60ms
 */
unsigned char Ultrasonic_Start(void)
{
	unsigned int now;

	if (s_busy)
	{
		return 0;
	}
	if (ULTRASONIC_ECHO)
	{
		return 0;                   /* 上次残留高电平(无回波/未接): 先等它落下 */
	}

	now = Tick_GetMs();
	if (s_triggered &&
		(unsigned int)(now - s_lastTriggerMs) < ULTRASONIC_MIN_INTERVAL_MS)
	{
		return 0;                   /* 模块要求两次测距间隔 >60ms */
	}

	/* 触发脉冲: 至少 10us 高; _nop_ 约 1.085us, 12 个约 13us */
	ULTRASONIC_TRIG = 1;
	_nop_();
	_nop_();
	_nop_();
	_nop_();
	_nop_();
	_nop_();
	_nop_();
	_nop_();
	_nop_();
	_nop_();
	_nop_();
	_nop_();
	ULTRASONIC_TRIG = 0;

	s_triggered = 1;
	s_lastTriggerMs = now;
	s_startMs = now;
	s_echoSeen = 0;
	g_echoTicks = 0;
	g_echoTiming = 1;               /* 中断只会在 Echo 为高时计数 */
	s_busy = 1;
	return 1;
}

/*
 * 函数: Ultrasonic_Poll
 * 功能: 轮询一次测距是否完成(非阻塞)
 * 参数: cm - 输出, 完成时写入 0~254=cm, 255=超时/无回波/异常
 * 返回: 1 = 有结果; 0 = 还在等 Echo
 * 说明: 需在主循环反复调用; 最长约 16ms(超时)或 5ms(未等到上升沿)
 *       后必定返回 1, 不会卡死
 */
unsigned char Ultrasonic_Poll(unsigned char *cm)
{
	unsigned int elapsed;
	unsigned int d;
	unsigned char ticks;

	if (!s_busy)
	{
		return 0;
	}

	if (ULTRASONIC_ECHO)
	{
		s_echoSeen = 1;
	}

	elapsed = (unsigned int)(Tick_GetMs() - s_startMs);

	/* Echo 高电平计数达到上限(16ms): 超量程/无回波 */
	if (g_echoTicks >= ULTRASONIC_TIMEOUT_TICKS)
	{
		g_echoTiming = 0;
		s_busy = 0;
		*cm = ULTRASONIC_DIST_FAR;
		return 1;
	}

	if (!ULTRASONIC_ECHO)
	{
		/* 看到过高电平或 ISR 已计到数: 回波结束, 计算距离 */
		if (s_echoSeen || g_echoTicks > 0)
		{
			g_echoTiming = 0;
			s_busy = 0;
			ticks = g_echoTicks;
			d = (unsigned int)ticks * 50U / 29U;
			if (d >= ULTRASONIC_DIST_FAR)
			{
				d = ULTRASONIC_DIST_FAR;
			}
			*cm = (unsigned char)d;
			return 1;
		}

		/* 一直没等到上升沿: 模块未接/异常, 超时返回远 */
		if (elapsed >= ULTRASONIC_RISE_TIMEOUT_MS)
		{
			g_echoTiming = 0;
			s_busy = 0;
			*cm = ULTRASONIC_DIST_FAR;
			return 1;
		}
	}

	/* 兜底超时: 理论上不会再走到这里 */
	if (elapsed >= (ULTRASONIC_RISE_TIMEOUT_MS + 25U))
	{
		g_echoTiming = 0;
		s_busy = 0;
		*cm = ULTRASONIC_DIST_FAR;
		return 1;
	}
	return 0;
}

/*
 * 函数: Ultrasonic_Abort
 * 功能: 取消当前测量并关闭 Echo 计数(退出模式/切换状态时用)
 */
void Ultrasonic_Abort(void)
{
	g_echoTiming = 0;
	g_echoTicks = 0;
	s_busy = 0;
	s_echoSeen = 0;
}
