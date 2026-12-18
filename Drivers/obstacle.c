/*
 * obstacle.c - 底盘左右红外避障传感器驱动
 * 硬件: 底盘 LM324 比较器输出 J5 OUT3/OUT4 -> P3.4/P3.5
 *       左避障默认 P3.5, 右避障默认 P3.4(可用 OBSTACLE_SWAP_LR 对调)
 * 逻辑: 低电平 = 检测到障碍(厂家程序注释"有信号为0")
 * 注意: P3.4/P3.5 与板上矩阵键盘共用, 运行中不要按键
 */

#include <REGX52.H>
#include "board_config.h"
#include "obstacle.h"

/*
 * 函数: Obstacle_Init
 * 功能: 初始化避障传感器引脚
 * 说明: 51 的 P3 口为准双向口, 作输入前先写 1 释放引脚
 */
void Obstacle_Init(void)
{
	OBSTACLE_LEFT = 1;
	OBSTACLE_RIGHT = 1;
}

/*
 * 函数: Obstacle_IsLeftBlocked
 * 功能: 读取左侧避障传感器
 * 返回: 1 = 左侧有障碍, 0 = 无
 */
unsigned char Obstacle_IsLeftBlocked(void)
{
	if (OBSTACLE_LEFT == OBSTACLE_BLOCKED_LEVEL)
	{
		return 1;
	}
	return 0;
}

/*
 * 函数: Obstacle_IsRightBlocked
 * 功能: 读取右侧避障传感器
 * 返回: 1 = 右侧有障碍, 0 = 无
 */
unsigned char Obstacle_IsRightBlocked(void)
{
	if (OBSTACLE_RIGHT == OBSTACLE_BLOCKED_LEVEL)
	{
		return 1;
	}
	return 0;
}
