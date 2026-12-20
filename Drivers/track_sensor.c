/*
 * track_sensor.c - 两路红外循迹传感器驱动
 * 硬件: 底盘 J5 OUT1/OUT2 -> P3.6/P3.7(具体映射见 Common/board_config.h)
 * 说明:
 *   51 的 P3 口为准双向口, 作输入前先写 1 关闭内部下拉;
 *   传感器信号经底盘 LM324 比较器整形后直接输出 0/1 逻辑电平。
 *   厂家资料: 黑色反射弱 -> 输出高电平 1(压到黑线);
 *             白色反射强 -> 输出低电平 0(白底)。
 *   若实物模块输出相反, 改 board_config.h 的 TRACK_LINE_ACTIVE_LEVEL。
 * 注意: P3.6/P3.7 与矩阵键盘、独立按键 K3/K4 共用, 循迹运行中不要按这些键;
 *       已与测速码盘(P3.2/P3.3)分开, 不需要再拔码盘线
 */

#include <REGX52.H>
#include "board_config.h"
#include "track_sensor.h"

/*
 * 函数: TrackSensor_Init
 * 功能: 初始化循迹传感器输入引脚
 * 说明: 写 1 释放准双向口, 允许外部比较器正常拉低/拉高
 */
void TrackSensor_Init(void)
{
	TRACK_LEFT = 1;
	TRACK_RIGHT = 1;
}

/*
 * 函数: TrackSensor_IsLeftOnLine
 * 功能: 读取左侧循迹传感器是否检测到黑线
 * 返回: 1 = 黑线(有效电平), 0 = 白底
 */
unsigned char TrackSensor_IsLeftOnLine(void)
{
#if (TRACK_LINE_ACTIVE_LEVEL != 0)
	if (TRACK_LEFT == 1)
#else
	if (TRACK_LEFT == 0)
#endif
	{
		return 1;
	}
	return 0;
}

/*
 * 函数: TrackSensor_IsRightOnLine
 * 功能: 读取右侧循迹传感器是否检测到黑线
 * 返回: 1 = 黑线(有效电平), 0 = 白底
 */
unsigned char TrackSensor_IsRightOnLine(void)
{
#if (TRACK_LINE_ACTIVE_LEVEL != 0)
	if (TRACK_RIGHT == 1)
#else
	if (TRACK_RIGHT == 0)
#endif
	{
		return 1;
	}
	return 0;
}
