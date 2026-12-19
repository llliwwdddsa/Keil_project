#ifndef __SERVO_H__
#define __SERVO_H__

/*
 * servo.h - 超声波云台舵机驱动接口
 * 硬件: 舵机信号线接 P2.7(见 board_config.h 的 SERVO_PWM/SERVO_*_TICKS)
 * 原理: Timer0 每 100us 进入一次, 驱动函数 Servo_Init/Servo_SetPosition
 *       只写全局脉宽变量; Timer0_ISR 内联 SERVO_ISR_TICK_100US() 宏产生
 *       50Hz PWM(20ms 周期 = 200 × 100us), 高电平宽度由 g_servoPulseTicks 决定
 * 分层: 只负责产生舵机 PWM, 何时转、转到哪由 App/agv.c 决定
 * 注意: 舵机平时保持中位; 仅避障卡死兜底时才左右扫描
 */

#define SERVO_POS_CENTER    0   /* 朝前(平时位置) */
#define SERVO_POS_LEFT      1   /* 扫描左侧 */
#define SERVO_POS_RIGHT     2   /* 扫描右侧 */

/* 初始化: 引脚拉低, 脉宽置中(需等待约 350ms 舵机才稳定到位) */
void Servo_Init(void);

/*
 * 函数: Servo_SetPosition
 * 功能: 设置舵机目标位置(立即写入对应脉宽)
 * 参数: pos - SERVO_POS_CENTER / SERVO_POS_LEFT / SERVO_POS_RIGHT
 * 注意: 舵机转动需要时间, 调用者改位置后要等约 350ms 再测距
 */
void Servo_SetPosition(unsigned char pos);

/*
 * 100us 中断共享接口(仅限 Timer0_ISR 内联调用, 不得在 ISR 里调用函数):
 * 51 中断函数一旦调用普通函数, 编译器会保存全部寄存器(约 56 周期),
 * 加上原 PWM 逻辑会超过 100us 周期, 所以用宏内联。
 * 变量由主循环单字节写入、中断读取, 单字节读写原子, 无需关中断。
 */
extern volatile unsigned char g_servoPulseTicks;    /* 当前脉宽(100us 数) */
extern volatile unsigned char g_servoPeriodCount;   /* 20ms 周期内计数 */

#define SERVO_ISR_TICK_100US() do { \
		g_servoPeriodCount++; \
		if (g_servoPeriodCount >= SERVO_PERIOD_TICKS) { \
			g_servoPeriodCount = 0; \
		} \
		if (g_servoPeriodCount < g_servoPulseTicks) { \
			SERVO_PWM = 1; \
		} else { \
			SERVO_PWM = 0; \
		} \
	} while (0)

#endif
