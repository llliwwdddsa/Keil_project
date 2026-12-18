#ifndef __TICK_H__
#define __TICK_H__

/*
 * tick.h - 1ms 系统时基(Timer2)
 * 定时器分工: Timer0 = 电机 PWM, Timer1 = 串口波特率, Timer2 = 1ms 时基
 */

void Tick_Init(void);
unsigned int Tick_GetMs(void);      /* 返回当前毫秒计数(16 位, 约 65 秒回绕) */

/*
 * 毫秒计数的原始值: 供外部中断 ISR 内直接读取用
 * (外部中断与 Timer2 同为默认优先级, ISR 内不会被 Timer2 打断, 16 位读取是原子的)
 * 主循环请使用 Tick_GetMs(), 不要直接读写这个变量
 */
extern volatile unsigned int g_tickMs;

#endif
