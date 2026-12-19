/*
 * servo.c - 超声波云台舵机驱动
 * 硬件: 舵机信号线 P2.7(见 board_config.h)
 * 原理: 与电机 PWM 共用 Timer0 100us 节拍:
 *       每 200 片(约 20ms)一个周期, 高电平长度由 g_servoPulseTicks 决定
 *       (5/14/23 = 0.5/1.4/2.3ms, 对应左/中/右)
 * 说明: 脉宽变量可能被主循环修改, 声明为 volatile; 单字节读写原子
 */

#include <REGX52.H>
#include "board_config.h"
#include "servo.h"

/* 与 Timer0_ISR 共享(声明见 servo.h): 中断内联使用, 不通过函数调用 */
volatile unsigned char g_servoPulseTicks = SERVO_CENTER_TICKS;
volatile unsigned char g_servoPeriodCount = 0;

/*
 * 函数: Servo_Init
 * 功能: 初始化舵机引脚和 PWM 状态, 默认居中
 */
void Servo_Init(void)
{
	SERVO_PWM = 0;
	g_servoPeriodCount = 0;
	g_servoPulseTicks = SERVO_CENTER_TICKS;
}

/*
 * 函数: Servo_SetPosition
 * 功能: 设置舵机位置(写入对应脉宽)
 * 参数: pos - SERVO_POS_CENTER / SERVO_POS_LEFT / SERVO_POS_RIGHT
 */
void Servo_SetPosition(unsigned char pos)
{
	unsigned char ticks;

	if (pos == SERVO_POS_LEFT)
	{
		ticks = SERVO_LEFT_TICKS;
	}
	else if (pos == SERVO_POS_RIGHT)
	{
		ticks = SERVO_RIGHT_TICKS;
	}
	else
	{
		ticks = SERVO_CENTER_TICKS;
	}

	/* 限幅: 防止错误配置把脉宽写到机械限位之外 */
	if (ticks < SERVO_MOVE_MIN_TICKS)
	{
		ticks = SERVO_MOVE_MIN_TICKS;
	}
	else if (ticks > SERVO_MOVE_MAX_TICKS)
	{
		ticks = SERVO_MOVE_MAX_TICKS;
	}
	g_servoPulseTicks = ticks;
}
