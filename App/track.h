#ifndef __TRACK_H__
#define __TRACK_H__

/*
 * track.h - 循迹模式(模式 2)状态机接口
 * 硬件依赖:
 *   Drivers/track_sensor(左右循迹传感器 P3.6 左 / P3.7 右)
 *   Drivers/motor(前进/差速转向) + Common/tick(1ms 时基)
 * 启动方式: 切到模式 2 后立即按当前传感器状态起步(直行/左转/右转);
 *   切走模式(切回 0/1)即停车。
 *
 * 循迹规则(黑线位于两路传感器中间, 压到黑线输出 1):
 *   左 1 右 0 -> 左转(线偏左, 把车头拉回黑线)
 *   左 0 右 1 -> 右转
 *   左 0 右 0 -> 直行(黑线居中)
 *   左 1 右 1 -> 直行(十字/宽黑区, 厂家例程未处理; 固定直行防原地打转)
 *
 * 状态编码(同时用于 LCD 显示):
 *   0=IDLE(未运行) 1=直行 2=左转 3=右转
 */

/* 初始化: 循迹传感器引脚置输入, 状态机复位为 IDLE(不启动电机) */
void Track_Init(void);

/* 进入循迹模式: 关闭测速外部中断, 按当前传感器状态立即启动 */
void Track_Start(void);

/* 退出循迹模式: 停车, 恢复测速外部中断并清零测速状态 */
void Track_Stop(void);

/*
 * 函数: Track_Update
 * 功能: 循迹控制周期更新(主循环每次调用, 内部 10ms 步进)
 * 参数: nowMs - 当前毫秒计数(Tick_GetMs())
 * 说明: 每 5ms 采样一次红外; 压黑线(0->1)连续 2 次(10ms)确认,
 *       离开黑线(1->0)立即生效; 只有目标状态变化才重新下发电机动作
 */
void Track_Update(unsigned int nowMs);

/* 取当前状态号(0=IDLE 1=直行 2=左转 3=右转), 供 LCD 显示 */
unsigned char Track_GetState(void);

/* 取当前下发的实车左轮/右轮占空比(0~100), 供 LCD 显示 */
unsigned char Track_GetDutyLeft(void);
unsigned char Track_GetDutyRight(void);

#endif
