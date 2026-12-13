/*
 * main.c - 电机驱动测试程序
 * 现象(小车架空时):
 *   前进 1.5s -> 刹车 0.3s -> 停 ->
 *   后退 1.5s -> 停 ->
 *   原地左转 0.8s -> 停 -> 原地右转 0.8s -> 停 ->
 *   半速前进 1.2s -> 全速前进 1.2s -> 停 1s, 循环
 * 注意: 第一次测试请把小车架空, 电源用底盘电池(7.2V), 防止冲下桌面
 */

#include "motor.h"
#include "delay.h"

void main(void)
{
	Motor_Init();			/* 初始化电机与 PWM, 上电默认停止 */

	while (1)
	{
		Motor_Forward();	/* 前进 */
		Delay_ms(1500);
		Motor_Brake();		/* 刹车演示 */
		Delay_ms(300);
		Motor_Stop();
		Delay_ms(200);

		Motor_Backward();	/* 后退 */
		Delay_ms(1500);
		Motor_Stop();
		Delay_ms(500);

		Motor_TurnLeft();	/* 原地左转 */
		Delay_ms(800);
		Motor_Stop();
		Delay_ms(500);

		Motor_TurnRight();	/* 原地右转 */
		Delay_ms(800);
		Motor_Stop();
		Delay_ms(500);

		/* 调速演示: 半速 -> 全速 */
		Motor_SetSpeed(MOTOR_LEFT, 50);
		Motor_SetSpeed(MOTOR_RIGHT, 50);
		Motor_Forward();
		Delay_ms(1200);

		Motor_SetSpeed(MOTOR_LEFT, 100);
		Motor_SetSpeed(MOTOR_RIGHT, 100);
		Delay_ms(1200);
		Motor_Stop();
		Delay_ms(1000);
	}
}
