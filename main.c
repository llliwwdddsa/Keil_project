/*
 * main.c - 蓝牙遥控小车
 * 蓝牙模块(HC-05/HC-06)接线:
 *   模块 VCC -> VCC, GND -> GND
 *   模块 TXD -> P3.0(单片机 RXD), 模块 RXD -> P3.1(单片机 TXD)
 *
 * 命令(单字符, 用蓝牙串口助手发送, 大小写均可):
 *   Q 前进   H 后退   Z 左转   Y 右转   S 停止
 *   另外: + 加速   - 减速   X 刹车(可选)
 *
 * 指示灯(流水灯模块, 低电平点亮):
 *   Q: L1 亮       H: L1 灭
 *   Z: L2 亮       Y: L2 灭
 *   S: L1、L2 全灭
 * 说明: P1.2~P1.7 是电机方向线, 不能拿来当指示灯
 *
 * 注意:
 *   1. 蓝牙控制时不要插 USB: 板载 CH340 和蓝牙模块都接在 P3.0/P3.1, 会抢线
 *   2. 烧录程序前先拔掉蓝牙模块的 TXD 线, 避免干扰下载
 *   3. 第一次测试先把小车架空
 */

#include "board_config.h"
#include "motor.h"
#include "delay.h"
#include "uart.h"

static unsigned char s_speed = 100;     /* 当前速度 30~100 */

/*
 * 函数: BT_SetSpeed
 * 功能: 调整速度并立即生效(范围 30~100)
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
	Motor_SetSpeed(MOTOR_LEFT, s_speed);
	Motor_SetSpeed(MOTOR_RIGHT, s_speed);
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
	case 'q':                       /* 前进: L1 亮 */
		LED_L1 = 0;
		Motor_Forward();
		break;
	case 'H':
	case 'h':                       /* 后退: L1 灭 */
		LED_L1 = 1;
		Motor_Backward();
		break;
	case 'Z':
	case 'z':                       /* 左转: L2 亮 */
		LED_L2 = 0;
		Motor_TurnLeft();
		break;
	case 'Y':
	case 'y':                       /* 右转: L2 灭 */
		LED_L2 = 1;
		Motor_TurnRight();
		break;
	case 'S':
	case 's':                       /* 停止: 两灯全灭 */
		LED_L1 = 1;
		LED_L2 = 1;
		Motor_Stop();
		break;
	case '+':                       /* 加速 */
		BT_SetSpeed(s_speed + 10);
		break;
	case '-':                       /* 减速 */
		BT_SetSpeed(s_speed - 10);
		break;
	case 'X':
	case 'x':                       /* 刹车 */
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
