#ifndef __AGV_H__
#define __AGV_H__

/*
 * agv.h - 自巡航避障状态机接口(左右红外避障)
 * 硬件依赖: Drivers/obstacle(左右红外) + Drivers/motor(电机)
 *           + Common/tick(1ms 时基)
 * 分层: 业务逻辑(状态机/避障决策), 不直接操作引脚
 *
 * 行为概述:
 *   - 直行时以 AGV_SPEED_PERCENT(55%) 平稳前进;
 *   - 仅右侧红外检测到障碍 -> 实车左转; 仅左侧 -> 实车右转;
 *   - 两侧同时检测到障碍 -> 先后退一小段, 再按红外状态转向;
 *   - 转弯最短保持 AGV_TURN_MIN_MS(250ms), 防止传感器抖动来回摆;
 *   - 状态机每 10ms 步进一次, 全程非阻塞。
 * 参数在 agv.c 顶部 AGV_* 宏, 改完重新编译烧录即可。
 */

/* 初始化避障传感器与状态机(电机保持停止) */
void Agv_Init(void);

/* 进入自巡航模式: 启动直行/避障状态机 */
void Agv_Start(void);

/* 退出自巡航模式: 停车并复位状态为 IDLE */
void Agv_Stop(void);

/*
 * 函数: Agv_Update
 * 功能: 自巡航避障状态机周期更新
 * 参数: nowMs - 当前毫秒计数(Tick_GetMs())
 * 说明: 主循环每次循环调用, 内部每 AGV_STEP_MS(10ms) 执行一步, 非阻塞
 */
void Agv_Update(unsigned int nowMs);

/* 取当前实车左轮占空比(0~100, 供 LCD 显示) */
unsigned char Agv_GetDutyLeft(void);

/* 取当前实车右轮占空比(0~100, 供 LCD 显示) */
unsigned char Agv_GetDutyRight(void);

/* 取当前状态机状态编号 0~4(供 LCD 显示: 1=直行 2=左转 3=右转 4=后退) */
unsigned char Agv_GetState(void);

#endif
