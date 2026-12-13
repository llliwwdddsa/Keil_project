/*
 * main.c - 蓝牙遥控小车(差速转向)
 * 蓝牙模块(HC-05/HC-06)接线:
 *   模块 VCC -> VCC, GND -> GND
 *   模块 TXD -> P3.0(单片机 RXD), 模块 RXD -> P3.1(单片机 TXD)
 *
 * 命令(单字符, 大小写均可):
 *   Q 前进 / H 后退 / Z 左转 / Y 右转 / S 停止
 *   + 加速 / - 减速 / X 刹车
 *
 * 控制逻辑(差速转向):
 *   - Q / H 决定前进还是后退, 并把两侧轮速恢复成当前设定速度
 *   - 行驶中按 Z: 左轮降为 MOTOR_STEER_PERCENT% 速度, 右轮不变 -> 边前进边左弯
 *   - 行驶中按 Y: 右轮降速, 左轮不变 -> 边前进边右弯
 *   - 左右键不改变前进/后退方向; 再按 Q 或 H 恢复直行
 *
 * 指示灯(流水灯模块, 低电平点亮):
 *   Q: L1 亮 / H: L1 灭 / Z: L2 亮 / Y: L2 灭 / S: 两灯全灭
 *   说明: P1.2~P1.7 是电机方向线, 不能拿来做指示灯
 *
 * 注意:
 *   1. 蓝牙控制时不要插 USB(CH340 与蓝牙模块都接在 P3.0/P3.1)
 *   2. 烧录前先拔掉蓝牙模块的 TXD 线
 *   3. 第一次测试先把小车架空
 */

#include "board_config.h"
#include "motor.h"
#include "delay.h"
#include "uart.h"

/* 行驶方向 */
#define DRIVE_STOP      0
#define DRIVE_FORWARD   1
#define DRIVE_BACKWARD  2

/* 转向状态 */
#define STEER_STRAIGHT  0
#define STEER_LEFT      1
#define STEER_RIGHT     2

static unsigned char s_drive = DRIVE_STOP;     /* 当前前进/后退状态 */
static unsigned char s_steer = STEER_STRAIGHT; /* 当前转向状态 */
static unsigned char s_speed = 100;            /* 基础速度 30~100 */

/*
 * 函数: AGV_Apply
 * 功能: 按"行驶方向 + 转向状态 + 基础速度"刷新两侧轮速和方向
 * 说明: 差速转向只改变内侧轮速度, 不改变前进/后退方向
 */
static void AGV_Apply(void)
{
	unsigned char innerSpeed;
	unsigned char leftSpeed;
	unsigned char rightSpeed;

	leftSpeed  = s_speed;
	rightSpeed = s_speed;

	/* 内侧轮降速: 速度 = 基础速度 * MOTOR_STEER_PERCENT / 100 */
	innerSpeed = (unsigned char)((unsigned int)s_speed * MOTOR_STEER_PERCENT / 100);

	if (s_steer == STEER_LEFT)
	{
		leftSpeed = innerSpeed;
	}
	else if (s_steer == STEER_RIGHT)
	{
		rightSpeed = innerSpeed;
	}

	Motor_SetSpeed(MOTOR_LEFT, leftSpeed);
	Motor_SetSpeed(MOTOR_RIGHT, rightSpeed);

	if (s_drive == DRIVE_FORWARD)
	{
		Motor_Forward();
	}
	else if (s_drive == DRIVE_BACKWARD)
	{
		Motor_Backward();
	}
	else
	{
		Motor_Stop();
	}
}

/*
 * 函数: BT_SetSpeed
 * 功能: 调整基础速度(范围 30~100), 立即生效
 */
static void BT_SetSpeed(unsigned char speed)
{
	if (speed > 100)
	{
		speed = 100;
	}
	if (speed < 30)
	{
		speed = 30;
	}

	s_speed = speed;
	AGV_Apply();
}

/*
 * 函数: BT_Command
 * 功能: 执行一条遥控命令, 并更新指示灯
 */
static void BT_Command(unsigned char cmd)
{
	switch (cmd)
	{
	case 'Q':
	case 'q':                       /* 前进: 直行, L1 亮 */
		s_drive = DRIVE_FORWARD;
		s_steer = STEER_STRAIGHT;
		LED_L1 = 0;
		LED_L2 = 1;
		AGV_Apply();
		break;
	case 'H':
	case 'h':                       /* 后退: 直行, L1 灭 */
		s_drive = DRIVE_BACKWARD;
		s_steer = STEER_STRAIGHT;
		LED_L1 = 1;
		LED_L2 = 1;
		AGV_Apply();
		break;
	case 'Z':
	case 'z':                       /* 左转: 只降左轮速度, 方向不变 */
		s_steer = STEER_LEFT;
		LED_L2 = 0;
		AGV_Apply();
		break;
	case 'Y':
	case 'y':                       /* 右转: 只降右轮速度, 方向不变 */
		s_steer = STEER_RIGHT;
		LED_L2 = 1;
		AGV_Apply();
		break;
	case 'S':
	case 's':                       /* 停止 */
		s_drive = DRIVE_STOP;
		s_steer = STEER_STRAIGHT;
		LED_L1 = 1;
		LED_L2 = 1;
		AGV_Apply();
		break;
	case '+':                       /* 加速 */
		BT_SetSpeed(s_speed + 10);
		break;
	case '-':                       /* 减速 */
		BT_SetSpeed(s_speed - 10);
		break;
	case 'X':
	case 'x':                       /* 刹车 */
		s_drive = DRIVE_STOP;
		s_steer = STEER_STRAIGHT;
		LED_L1 = 1;
		LED_L2 = 1;
		Motor_Brake();
		break;
	default:
		break;
	}
}

void main(void)
{
	unsigned char byte;

	/* 上电先关灯(流水灯低电平点亮) */
	LED_L1 = 1;
	LED_L2 = 1;

	Motor_Init();               /* 电机停转, 启动 PWM */
	BT_SetSpeed(100);           /* 默认全速 */
	Delay_ms(50);               /* 上电稳定延时 */
	UART_Init();                /* 9600 波特率, 开接收中断 */

	while (1)
	{
		while (UART_GetByte(&byte))
		{
			BT_Command(byte);
		}
	}
}
