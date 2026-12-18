#ifndef __OBSTACLE_H__
#define __OBSTACLE_H__

/*
 * obstacle.h - 底盘左右红外避障传感器驱动接口
 * 硬件: 底盘 J5 的 OUT3/OUT4 -> 实验板 P3.4/P3.5
 *       默认左避障 = P3.5(OUT4), 右避障 = P3.4(OUT3)
 *       低电平 = 检测到障碍(厂家程序"有信号为0")
 *       (可在 board_config.h 用 OBSTACLE_SWAP_LR 对调左右)
 * 分层: 只做引脚初始化与电平读取, 避障决策在 App/agv.c
 * 注意: P3.4/P3.5 与板上矩阵键盘共用, 自巡航运行中不要按板上按键
 */

/* 初始化: 准双向口作输入前先写 1 释放引脚 */
void Obstacle_Init(void);

/* 返回 1 = 左侧检测到障碍, 0 = 无 */
unsigned char Obstacle_IsLeftBlocked(void);

/* 返回 1 = 右侧检测到障碍, 0 = 无 */
unsigned char Obstacle_IsRightBlocked(void);

#endif
