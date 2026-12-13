#ifndef __TICK_H__
#define __TICK_H__

/*
 * tick.h - 1ms 系统时基(Timer2)
 * 定时器分工: Timer0 = 电机 PWM, Timer1 = 串口波特率, Timer2 = 1ms 时基
 */

void Tick_Init(void);
unsigned int Tick_GetMs(void);      /* 返回当前毫秒计数(16 位, 约 65 秒回绕) */

#endif
