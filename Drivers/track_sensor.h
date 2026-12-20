#ifndef __TRACK_SENSOR_H__
#define __TRACK_SENSOR_H__

/*
 * track_sensor.h - 两路红外循迹传感器驱动接口
 * 硬件: 底盘四路红外模块 J5 OUT1/OUT2 -> 实验板 P3.6/P3.7(见 board_config.h)
 *       具体引脚、左右互换、有效电平见 Common/board_config.h 的 TRACK_* 宏
 * 原理: 传感器压到黑线时反光弱, 输出有效电平(默认高电平 1);
 *       在白底上反光强, 输出相反电平(默认低电平 0)
 * 分层: 只负责引脚初始化与电平读取, 循迹决策在 App/track.c
 * 注意: P3.6/P3.7 与矩阵键盘、独立按键 K3/K4 共用, 循迹运行中不要按这些键;
 *       已与测速码盘(P3.2/P3.3)分开, 不需要再拔码盘线
 */

/* 初始化: P3.6/P3.7 写 1, 作为准双向口输入 */
void TrackSensor_Init(void);

/* 读取左侧循迹传感器: 返回 1 = 检测到黑线, 0 = 未检测到 */
unsigned char TrackSensor_IsLeftOnLine(void);

/* 读取右侧循迹传感器: 返回 1 = 检测到黑线, 0 = 未检测到 */
unsigned char TrackSensor_IsRightOnLine(void);

#endif
