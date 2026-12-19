/*
 * encoder.c - 测速码盘(槽型光耦)驱动
 * 硬件: 两个 MH-Sensor 测速模块
 *       模块 VCC->5V, GND->GND, D0->P3.2(右轮)/P3.3(左轮), A0 不用
 *       码盘 20 格, 轮径约 6.5cm -> 1 个脉冲约走 1cm(厂家参考程序结论)
 * 原理: D0 每过一个码盘格产生一个下降沿 -> 外部中断0/1;
 *       中断内直接读 g_tickMs 记录脉冲时刻并算出脉冲周期,
 *       主循环用 1000/周期 得到速度(脉冲/秒);
 *       同时累计脉冲总数(16位), 供 App/agv.c 估算后退距离和检测转弯堵转。
 *       时间戳在中断内完成, 所以主循环刷 LCD、算 PID 的耗时不会影响测速精度。
 * 注意:
 *   1. 中断里不调用任何函数, 保证 51 中断短小、寄存器安全
 *   2. 使用测速前必须拔掉底盘 J5 排线(循迹 OUT1/OUT2 也占用 P3.2/P3.3)
 */

#include <REGX52.H>
#include "board_config.h"
#include "encoder.h"
#include "tick.h"

#define ENC_PERIOD_MIN_MS   4       /* 小于 4ms 的脉冲间隔视为干扰(最高 250 脉冲/秒) */
#define ENC_PERIOD_MAX_MS   200     /* 大于 200ms 视为重新起步或停转 */
#define ENC_STALE_MS        150     /* 超过 150ms 没有新脉冲则速度按 0 处理 */

#if (ENCODER_SWAP_LR == 0)
	#define ENC_INT0_WHEEL   ENC_RIGHT
	#define ENC_INT1_WHEEL   ENC_LEFT
#else
	#define ENC_INT0_WHEEL   ENC_LEFT
	#define ENC_INT1_WHEEL   ENC_RIGHT
#endif

static volatile unsigned int s_lastEdgeMs[2];   /* 最近一次脉冲时刻(ms), 中断写主循环读 */
static volatile unsigned int s_periodMs[2];     /* 最近测到的脉冲周期(ms), 中断写主循环读 */
static volatile unsigned int s_pulseCount[2];   /* 累计脉冲数(供避障估算距离/堵转) */

/*
 * 函数: Encoder_Init
 * 功能: 复位测速状态, 配置外部中断0/1 为下降沿触发
 */
void Encoder_Init(void)
{
	s_lastEdgeMs[ENC_LEFT] = 0;
	s_periodMs[ENC_LEFT] = 0;
	s_pulseCount[ENC_LEFT] = 0;
	s_lastEdgeMs[ENC_RIGHT] = 0;
	s_periodMs[ENC_RIGHT] = 0;
	s_pulseCount[ENC_RIGHT] = 0;

	IT0 = 1;                        /* 外部中断0: 下降沿触发(码盘齿经过) */
	IE0 = 0;
	EX0 = 1;

	IT1 = 1;                        /* 外部中断1: 下降沿触发 */
	IE1 = 0;
	EX1 = 1;

	EA = 1;
}

/*
 * 函数: Encoder_Int0ISR
 * 功能: 外部中断0(P3.2) 测速: 记录脉冲时刻并更新周期(默认右轮)
 * 说明: 用寄存器组1, 不改动主循环的寄存器组0;
 *       与 Timer2 同为默认优先级, 读 g_tickMs 期间不会被 Timer2 改写
 */
void Encoder_Int0ISR(void) interrupt 0 using 1
{
	unsigned int now;
	unsigned int dt;

	s_pulseCount[ENC_INT0_WHEEL]++;
	now = g_tickMs;
	dt = (unsigned int)(now - s_lastEdgeMs[ENC_INT0_WHEEL]);
	s_lastEdgeMs[ENC_INT0_WHEEL] = now;

	if (dt >= ENC_PERIOD_MIN_MS && dt <= ENC_PERIOD_MAX_MS)
	{
		s_periodMs[ENC_INT0_WHEEL] = dt;
	}
	else
	{
		s_periodMs[ENC_INT0_WHEEL] = 0;     /* 首脉冲或间隔异常, 周期作废 */
	}
}

/*
 * 函数: Encoder_Int1ISR
 * 功能: 外部中断1(P3.3) 测速: 记录脉冲时刻并更新周期(默认左轮)
 */
void Encoder_Int1ISR(void) interrupt 2 using 1
{
	unsigned int now;
	unsigned int dt;

	s_pulseCount[ENC_INT1_WHEEL]++;
	now = g_tickMs;
	dt = (unsigned int)(now - s_lastEdgeMs[ENC_INT1_WHEEL]);
	s_lastEdgeMs[ENC_INT1_WHEEL] = now;

	if (dt >= ENC_PERIOD_MIN_MS && dt <= ENC_PERIOD_MAX_MS)
	{
		s_periodMs[ENC_INT1_WHEEL] = dt;
	}
	else
	{
		s_periodMs[ENC_INT1_WHEEL] = 0;
	}
}

/*
 * 函数: Encoder_GetSpeedPps
 * 功能: 计算某侧车轮当前速度
 * 参数: wheel - ENC_LEFT / ENC_RIGHT
 *       nowMs - 当前毫秒计数
 * 返回: 脉冲/秒; 周期无效或已停转(超过 ENC_STALE_MS 没脉冲)返回 0
 */
unsigned int Encoder_GetSpeedPps(unsigned char wheel, unsigned int nowMs)
{
	unsigned int period;
	unsigned int last;
	unsigned char ea;

	ea = EA;                        /* 保存原中断状态, 结束后恢复 */
	EA = 0;                         /* 关总中断, 防止读到中断更新了一半的 16 位数据 */
	period = s_periodMs[wheel];
	last = s_lastEdgeMs[wheel];
	EA = ea;

	if (period == 0)
	{
		return 0;
	}
	if ((unsigned int)(nowMs - last) > ENC_STALE_MS)
	{
		return 0;
	}

	return 1000U / period;
}

/*
 * 函数: Encoder_GetPulseCount
 * 功能: 读取某侧车轮累计脉冲数
 * 参数: wheel - ENC_LEFT / ENC_RIGHT
 * 返回: 自 Encoder_Init 以来累计脉冲数(16位, 约65秒高速后回绕)
 * 说明: 关中断读 16 位数据, 防止读到一半被外部中断改写;
 *       调用者用两次采样差值估算行走距离(1脉冲≈1cm)
 */
unsigned int Encoder_GetPulseCount(unsigned char wheel)
{
	unsigned int count;
	unsigned char ea;

	ea = EA;                        /* 保存原中断状态 */
	EA = 0;
	count = s_pulseCount[wheel];
	EA = ea;

	return count;
}
