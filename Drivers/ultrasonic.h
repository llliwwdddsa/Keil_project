#ifndef __ULTRASONIC_H__
#define __ULTRASONIC_H__

/*
 * ultrasonic.h - HC-SR04 超声波测距驱动接口(非阻塞)
 * 硬件: Trig = P2.1, Echo = P2.0(见 board_config.h)
 * 原理: Trig 给 >=10us 高脉冲, 模块自动发 8 个 40kHz 脉冲;
 *       Echo 高电平宽度 = 往返时间; Timer0 的 100us 中断对 Echo 计数
 *       距离 cm ≈ ticks * 100us / 58us = ticks * 50 / 29(整数运算)
 * 非阻塞用法(不等待回波, 主循环可继续做别的事):
 *   1) 需要测距时调用 Ultrasonic_Start(): 若当前空闲且间隔>=60ms 则发触发脉冲
 *      并立即返回 1; 忙/间隔不够/Echo残留高电平时返回 0;
 *   2) 主循环每次循环调用 Ultrasonic_Poll(&d): 测距完成时返回 1, d 为结果
 *      (0~254=cm, 255=无回波/超时/模块异常); 未完成返回 0;
 *   3) 切换模式/取消测量时调用 Ultrasonic_Abort() 立即复位
 * 注意: Start 只有 13us 触发脉冲的短延时(12 个 _nop_), 之后全程非阻塞;
 *       Echo 计数依赖 Timer0 100us 中断(与电机/舵机共用节拍, 宏内联)
 */

/* 初始化 Trig/Echo 引脚与内部状态 */
void Ultrasonic_Init(void);

/*
 * 函数: Ultrasonic_Start
 * 功能: 开始一次非阻塞测距(发触发脉冲, 清零计数)
 * 返回: 1 = 已启动; 0 = 正忙 / Echo 残留高电平 / 间隔不足 60ms
 */
unsigned char Ultrasonic_Start(void);

/*
 * 函数: Ultrasonic_Poll
 * 功能: 轮询测距结果(非阻塞)
 * 参数: cm - 输出, 测距完成时写入距离(0~254=cm, 255=无回波/异常)
 * 返回: 1 = 本次有结果, 0 = 仍在等待
 * 说明: 必须在主循环里频繁调用直到返回 1; 内部含超时保护,
 *       最坏约 20ms 内一定结束, 不会永久等待
 */
unsigned char Ultrasonic_Poll(unsigned char *cm);

/* 取消/复位当前测距(关闭 Echo 计数, 清除忙状态) */
void Ultrasonic_Abort(void);

/*
 * 100us 中断共享接口(仅限 Timer0_ISR 内联调用, 不得在 ISR 里调用函数):
 * 原因同 servo.h; 变量由主循环启动/停止, 中断只做加一
 */
extern volatile unsigned char g_echoTiming;   /* 1=正在统计 Echo 高电平 */
extern volatile unsigned char g_echoTicks;    /* Echo 高电平 100us 计数 */

#define ULTRASONIC_ISR_TICK_100US() do { \
		if (g_echoTiming && ULTRASONIC_ECHO && \
			g_echoTicks < ULTRASONIC_TIMEOUT_TICKS) { \
			g_echoTicks++; \
		} \
	} while (0)

#endif
