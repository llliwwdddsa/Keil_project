/*
 * main.c - 红外遥控小车
 * 按键(配套 Car MP3 NEC 遥控器):
 *   2 前进 / 8 后退 / 4 原地左转 / 6 原地右转 / 5 停止
 *   1 低速(50%) / 3 全速(100%) / 0 刹车
 * 调试提示:
 *   - 上电后 L1 闪两下, 说明程序在运行
 *   - 每收到一帧有效遥控信号, L1 翻转一次, 用来判断接收是否正常
 * 注意:
 *   1. 做遥控实验必须拔掉底盘 J5 上 OUT1 -> P3.2 的杜邦线
 *   2. 第一次测试先把小车架空; 电源用底盘 7.2V 电池(USB 带不动电机)
 *   3. 按键是"持续行驶", 按 5 停止
 */

#include "board_config.h"
#include "motor.h"
#include "delay.h"
#include "ir.h"

void main(void)
{
	unsigned char key;

	/* 上电先关灯(流水灯低电平点亮) */
	LED_L1 = 1;
	LED_L2 = 1;

	Motor_Init();			/* 电机停转, 启动 PWM */
	Delay_ms(50);			/* 等红外接收头稳定 */
	IR_Init();

	/* 启动提示: L1 闪两下, 表示程序已运行 */
	LED_L1 = 0;
	Delay_ms(120);
	LED_L1 = 1;
	Delay_ms(120);
	LED_L1 = 0;
	Delay_ms(120);
	LED_L1 = 1;

	while (1)
	{
		key = IR_GetKey();

		if (key != 0)
		{
			LED_L1 = !LED_L1;	/* 收到有效遥控帧的提示 */
		}

		switch (key)
		{
		case IR_KEY_2:		/* 前进 */
			Motor_Forward();
			break;
		case IR_KEY_8:		/* 后退 */
			Motor_Backward();
			break;
		case IR_KEY_4:		/* 原地左转 */
			Motor_TurnLeft();
			break;
		case IR_KEY_6:		/* 原地右转 */
			Motor_TurnRight();
			break;
		case IR_KEY_5:		/* 停止(滑行) */
			Motor_Stop();
			break;
		case IR_KEY_0:		/* 刹车 */
			Motor_Brake();
			break;
		case IR_KEY_1:		/* 低速 50% */
			Motor_SetSpeed(MOTOR_LEFT, 50);
			Motor_SetSpeed(MOTOR_RIGHT, 50);
			break;
		case IR_KEY_3:		/* 全速 100% */
			Motor_SetSpeed(MOTOR_LEFT, 100);
			Motor_SetSpeed(MOTOR_RIGHT, 100);
			break;
		default:
			break;
		}
	}
}
