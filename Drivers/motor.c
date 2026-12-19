/*
 * motor.c - L293D 双电机驱动
 * 硬件连接(详见 Common/board_config.h):
 *   通道 A: EN1=P1.4, IN1=P1.2, IN2=P1.3
 *   通道 B: EN2=P1.5, IN3=P1.6, IN4=P1.7
 * 调速方式: 定时器0 每 100us 中断一次, 对 EN 脚做软件 PWM(约 250Hz, 40 级, 每级 2.5%)
 * 定时器共享: 同一个 100us 中断还驱动舵机 PWM 和超声波 Echo 计数, 三者共用 Timer0,
 *             中断里必须用宏内联, 禁止调用函数(否则保存寄存器会超过 100us 周期)
 */

#include "board_config.h"
#include "motor.h"
#include "servo.h"
#include "ultrasonic.h"

/* ---------- 左右轮到 L293D 通道的映射 ---------- */
#if (MOTOR_LEFT_CHANNEL == 0)
	#define LEFT_EN     MOTOR_A_EN
	#define LEFT_IN1    MOTOR_A_IN1
	#define LEFT_IN2    MOTOR_A_IN2
	#define RIGHT_EN    MOTOR_B_EN
	#define RIGHT_IN1   MOTOR_B_IN3
	#define RIGHT_IN2   MOTOR_B_IN4
#else
	#define LEFT_EN     MOTOR_B_EN
	#define LEFT_IN1    MOTOR_B_IN3
	#define LEFT_IN2    MOTOR_B_IN4
	#define RIGHT_EN    MOTOR_A_EN
	#define RIGHT_IN1   MOTOR_A_IN1
	#define RIGHT_IN2   MOTOR_A_IN2
#endif

/* ---------- 方向定义 ---------- */
#define DIR_STOP      0
#define DIR_FORWARD   1
#define DIR_BACKWARD  2

/* ---------- 定时器0 重装值(约 100us @ 11.0592MHz, 12T) ---------- */
#define T0_RELOAD_H   0xFF
#define T0_RELOAD_L   0xA4

/* ---------- 模块内部状态 ---------- */
static unsigned char s_leftSpeed  = 100;          /* 设定速度 0~100 */
static unsigned char s_rightSpeed = 100;
static volatile unsigned char s_leftTicks  = 0;   /* 当前占空比 0~PWM_STEPS, 中断与主循环共用 */
static volatile unsigned char s_rightTicks = 0;  /* 当前占空比 0~PWM_STEPS, 中断与主循环共用 */
static unsigned char s_pwmTick = 0;               /* PWM 计数 0~PWM_STEPS-1, 仅中断使用 */

/*
 * 函数: Motor_SpeedToTicks
 * 功能: 把 0~100 的速度百分比换算成 PWM 时间片数(0~PWM_STEPS)
 */
static unsigned char Motor_SpeedToTicks(unsigned char percent)
{
	if (percent > 100)
	{
		percent = 100;
	}
	return (unsigned char)((unsigned int)percent * PWM_STEPS / 100);
}

/*
 * 函数: Motor_SetLeftDir
 * 功能: 设置左轮方向(停止/正转/反转)
 * 注意: 先停掉 EN 再改 IN, 避免换向瞬间电流冲击
 */
static void Motor_SetLeftDir(unsigned char dir)
{
	s_leftTicks = 0;
	LEFT_EN = 0;

#if (MOTOR_LEFT_INVERT)
	if (dir == DIR_FORWARD)
	{
		dir = DIR_BACKWARD;
	}
	else if (dir == DIR_BACKWARD)
	{
		dir = DIR_FORWARD;
	}
#endif

	switch (dir)
	{
	case DIR_FORWARD:
		LEFT_IN1 = LEFT_FWD_IN1;
		LEFT_IN2 = LEFT_FWD_IN2;
		break;
	case DIR_BACKWARD:
		LEFT_IN1 = !LEFT_FWD_IN1;
		LEFT_IN2 = !LEFT_FWD_IN2;
		break;
	default:
		LEFT_IN1 = 0;
		LEFT_IN2 = 0;
		break;
	}
}

/*
 * 函数: Motor_SetRightDir
 * 功能: 设置右轮方向(停止/正转/反转)
 */
static void Motor_SetRightDir(unsigned char dir)
{
	s_rightTicks = 0;
	RIGHT_EN = 0;

#if (MOTOR_RIGHT_INVERT)
	if (dir == DIR_FORWARD)
	{
		dir = DIR_BACKWARD;
	}
	else if (dir == DIR_BACKWARD)
	{
		dir = DIR_FORWARD;
	}
#endif

	switch (dir)
	{
	case DIR_FORWARD:
		RIGHT_IN1 = RIGHT_FWD_IN1;
		RIGHT_IN2 = RIGHT_FWD_IN2;
		break;
	case DIR_BACKWARD:
		RIGHT_IN1 = !RIGHT_FWD_IN1;
		RIGHT_IN2 = !RIGHT_FWD_IN2;
		break;
	default:
		RIGHT_IN1 = 0;
		RIGHT_IN2 = 0;
		break;
	}
}

/*
 * 函数: Motor_StartMove
 * 功能: 按当前设定的速度给左右轮装载 PWM 占空比
 */
static void Motor_StartMove(void)
{
	s_leftTicks  = Motor_SpeedToTicks(s_leftSpeed);
	s_rightTicks = Motor_SpeedToTicks(s_rightSpeed);
}

/*
 * 函数: Motor_GetTurnTicks
 * 功能: 计算转向时两侧 EN 的占空比
 * 说明: 转向速度取当前设定速度, 但不超过 MOTOR_TURN_PERCENT。
 *       这样整体调速后转向也会跟着变慢, 同时保留转向的最大限速,
 *       避免转向太快变成原地打转。
 */
static unsigned char Motor_GetTurnTicks(void)
{
	unsigned char speed = s_leftSpeed;

	if (speed > MOTOR_TURN_PERCENT)
	{
		speed = MOTOR_TURN_PERCENT;
	}
	return Motor_SpeedToTicks(speed);
}

/*
 * 函数: Motor_Init
 * 功能: 初始化电机引脚为停止状态, 并启动 100us 定时中断(PWM)
 */
void Motor_Init(void)
{
	/* 上电先把电机置为停止 */
	LEFT_EN = 0;
	LEFT_IN1 = 0;
	LEFT_IN2 = 0;
	RIGHT_EN = 0;
	RIGHT_IN1 = 0;
	RIGHT_IN2 = 0;

	s_leftSpeed  = 100;
	s_rightSpeed = 100;
	s_leftTicks  = 0;
	s_rightTicks = 0;
	s_pwmTick    = 0;

	/* 定时器0: 模式1(16 位), 每约 100us 中断一次 */
	TMOD = (TMOD & 0xF0) | 0x01;
	TH0 = T0_RELOAD_H;
	TL0 = T0_RELOAD_L;
	ET0 = 1;
	EA  = 1;
	TR0 = 1;
}

/*
 * 函数: Motor_SetSpeed
 * 功能: 设置单侧电机速度并立即生效(可在运行中调用)
 * 参数: motor   - MOTOR_LEFT / MOTOR_RIGHT
 *       percent - 0~100
 */
void Motor_SetSpeed(unsigned char motor, unsigned char percent)
{
	if (percent > 100)
	{
		percent = 100;
	}

	if (motor == MOTOR_LEFT)
	{
		s_leftSpeed = percent;
		s_leftTicks = Motor_SpeedToTicks(percent);
	}
	else
	{
		s_rightSpeed = percent;
		s_rightTicks = Motor_SpeedToTicks(percent);
	}
}

/*
 * 函数: Motor_Forward
 * 功能: 两轮正转, 小车前进
 */
void Motor_Forward(void)
{
	Motor_SetLeftDir(DIR_FORWARD);
	Motor_SetRightDir(DIR_FORWARD);
	Motor_StartMove();
}

/*
 * 函数: Motor_Backward
 * 功能: 两轮反转, 小车后退
 */
void Motor_Backward(void)
{
	Motor_SetLeftDir(DIR_BACKWARD);
	Motor_SetRightDir(DIR_BACKWARD);
	Motor_StartMove();
}

/*
 * 函数: Motor_TurnLeft
 * 功能: 左转: 左轮 IN 置停止(两个输入都为 0), 右轮正转
 * 说明: 两侧 EN 都保持 PWM 输出, 内侧轮相当于"刹车", 外侧轮前进。
 *       这样即使 J3 的 EN1/EN2 两根线接反, 也保证有一侧轮子被驱动;
 *       转向速度取 min(当前速度, MOTOR_TURN_PERCENT);
 *       按住左转命令会持续左转, 松开即停
 */
void Motor_TurnLeft(void)
{
	Motor_SetLeftDir(DIR_STOP);
	Motor_SetRightDir(DIR_FORWARD);
	s_leftTicks  = Motor_GetTurnTicks();
	s_rightTicks = Motor_GetTurnTicks();
}

/*
 * 函数: Motor_TurnRight
 * 功能: 右转: 右轮 IN 置停止, 左轮正转
 * 说明: 同样让两侧 EN 都保持 PWM, 内侧轮刹车、外侧轮前进;
 *       转向速度取 min(当前速度, MOTOR_TURN_PERCENT)
 */
void Motor_TurnRight(void)
{
	Motor_SetLeftDir(DIR_FORWARD);
	Motor_SetRightDir(DIR_STOP);
	s_leftTicks  = Motor_GetTurnTicks();
	s_rightTicks = Motor_GetTurnTicks();
}


/*
 * 函数: Motor_Stop
 * 功能: 停止电机(关闭 EN, 自由滑行)
 */
void Motor_Stop(void)
{
	Motor_SetLeftDir(DIR_STOP);
	Motor_SetRightDir(DIR_STOP);
	s_leftTicks  = 0;
	s_rightTicks = 0;
}

/*
 * 函数: Motor_Brake
 * 功能: 刹车(两输出同时拉高, 电机绕组短接制动)
 */
void Motor_Brake(void)
{
	s_leftTicks  = PWM_STEPS;
	s_rightTicks = PWM_STEPS;
	LEFT_IN1  = 1;
	LEFT_IN2  = 1;
	RIGHT_IN1 = 1;
	RIGHT_IN2 = 1;
}

/*
 * 函数: Timer0_ISR
 * 功能: 定时器0 中断, 每 100us 执行一次, 产生左右两路软件 PWM
 */
void Timer0_ISR(void) interrupt 1
{
	TH0 = T0_RELOAD_H;
	TL0 = T0_RELOAD_L;

	s_pwmTick++;
	if (s_pwmTick >= PWM_STEPS)
	{
		s_pwmTick = 0;
	}

	if (s_pwmTick < s_leftTicks)
	{
		LEFT_EN = 1;
	}
	else
	{
		LEFT_EN = 0;
	}

	if (s_pwmTick < s_rightTicks)
	{
		RIGHT_EN = 1;
	}
	else
	{
		RIGHT_EN = 0;
	}

	/* 同一个 100us 节拍驱动舵机(P2.7)和超声波 Echo 计时:
	 * 必须用宏内联, 不能在中断里调用函数 */
	SERVO_ISR_TICK_100US();
	ULTRASONIC_ISR_TICK_100US();
}
