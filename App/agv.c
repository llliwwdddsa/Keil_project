/*
 * agv.c - 自巡航避障状态机(左右红外避障)
 * 硬件: 左右红外避障传感器(P3.5/P3.4, 低电平=障碍, 见 board_config.h)
 *       L293D 电机驱动(Drivers/motor) + 1ms 时基(Common/tick)
 * 分层: 应用层业务逻辑, 不直接操作引脚(只调用 obstacle/motor 接口)
 *
 * 状态机(每 10ms 步进一次, 全程非阻塞):
 *   传感器每个步进采样一次, 连续 AGV_SENSOR_CONFIRM(2) 次一致才更新
 *   稳定值(消抖 20ms), 避免偶发干扰导致误动作。
 *
 *   状态              动作                        转移条件
 *   IDLE              停车                        仅 Agv_Start/Stop 切换
 *   CRUISE            直行 55%                    两侧都挡 -> BACK
 *                                                  仅右挡 -> TURN_LEFT(实车左转)
 *                                                  仅左挡 -> TURN_RIGHT(实车右转)
 *   TURN_LEFT         实车左转(左轮刹/右轮 50%)    保持至少 250ms;
 *                     右红外清除且时间到 -> CRUISE
 *                     左侧也挡(两侧都挡)且 >=250ms -> BACK
 *                     仅左侧挡(右侧已清) -> TURN_RIGHT
 *                     转弯超过 1500ms 仍未清除 -> BACK(防传感器异常一直转)
 *   TURN_RIGHT        实车右转(与 TURN_LEFT 镜像)
 *   BACK              后退 45%, 持续 300ms         结束后:
 *                     两侧都挡 -> 左右交替尝试转弯(s_bothDir)
 *                     仅右挡 -> TURN_LEFT, 仅左挡 -> TURN_RIGHT, 无 -> CRUISE
 *
 * 物理映射说明:
 *   - 当前底盘接线/电机通道映射下 Motor_TurnRight() 才是实车左转,
 *     Motor_TurnLeft() 才是实车右转(见 board_config.h 的 AGV_TURN_SWAP_LR);
 *     若实测转弯方向与障碍相反, 先改这个宏。
 *   - 左右红外若实测相反(手挡左边却判断成右边), 改 OBSTACLE_SWAP_LR。
 *   - 直行/后退的开环补偿与 main.c 保持一致:
 *     按实车左/右算好占空比后交叉赋给逻辑 LEFT/RIGHT 通道。
 */

#include "board_config.h"
#include "agv.h"
#include "motor.h"
#include "obstacle.h"
#include "tick.h"

/* ---------- 可调参数 ---------- */
#define AGV_SPEED_PERCENT     55    /* 自巡航直行占空比(%) */
#define AGV_TURN_PERCENT      50    /* 避障转弯外侧轮占空比(%) */
#define AGV_BACK_PERCENT      45    /* 两侧障碍后退占空比(%) */
#define AGV_STEP_MS           10    /* 状态机步进周期(ms) */
#define AGV_SENSOR_CONFIRM    2     /* 红外连续确认次数(消抖, 2*10ms=20ms) */
#define AGV_TURN_MIN_MS       250   /* 每次转弯最短保持时间(ms), 防抖/防急回 */
#define AGV_TURN_MAX_MS       1500  /* 单次转弯最长时间(ms), 超时先退再判断 */
#define AGV_BACK_MS           300   /* 两侧障碍后退时间(ms) */

/* ---------- 状态定义(同时用于 LCD 显示) ---------- */
#define AGV_ST_IDLE           0
#define AGV_ST_CRUISE         1     /* 直行 */
#define AGV_ST_TURN_LEFT      2     /* 实车左转(右侧有障碍) */
#define AGV_ST_TURN_RIGHT     3     /* 实车右转(左侧有障碍) */
#define AGV_ST_BACK           4     /* 两侧都有障碍, 先后退 */

static unsigned char s_state = AGV_ST_IDLE;
static unsigned int  s_stateMs = 0;         /* 进入当前状态的时间 */
static unsigned int  s_lastStepMs = 0;      /* 上次状态机步进时间 */
static unsigned char s_dutyLeft = 0;        /* 实车左轮占空比(显示用) */
static unsigned char s_dutyRight = 0;       /* 实车右轮占空比(显示用) */
static unsigned char s_leftStable = 0;      /* 消抖后的左侧红外状态: 1=有障碍 */
static unsigned char s_rightStable = 0;     /* 消抖后的右侧红外状态 */
static unsigned char s_leftCnt = 0;         /* 左侧状态变化连续计数 */
static unsigned char s_rightCnt = 0;        /* 右侧状态变化连续计数 */
static unsigned char s_bothDir = 0;         /* 两侧都挡时下次尝试转向: 0=左 1=右 */

/*
 * 函数: Agv_Trim
 * 功能: 给基础占空比叠加补偿并限幅到 0~100
 * 参数: percent - 基础占空比(%)
 *       trim    - 补偿百分点(正数加快, 负数减慢)
 * 返回: 限幅后的占空比(%)
 */
static unsigned char Agv_Trim(unsigned char percent, int trim)
{
	int value;

	value = (int)percent + trim;
	if (value > 100)
	{
		value = 100;
	}
	else if (value < 0)
	{
		value = 0;
	}
	return (unsigned char)value;
}

/*
 * 函数: Agv_ApplyForward
 * 功能: 直行: 按实车左右补偿后低速前进
 * 说明: 映射与 main.c 开环前进一致(逻辑 LEFT=实车右轮, RIGHT=实车左轮)
 */
static void Agv_ApplyForward(void)
{
	unsigned char left;
	unsigned char right;

	left  = Agv_Trim(AGV_SPEED_PERCENT, OPENLOOP_TRIM_L_FWD);
	right = Agv_Trim(AGV_SPEED_PERCENT, OPENLOOP_TRIM_R_FWD);

	Motor_SetSpeed(MOTOR_LEFT, right);
	Motor_SetSpeed(MOTOR_RIGHT, left);
	Motor_Forward();

	s_dutyLeft = left;
	s_dutyRight = right;
}

/*
 * 函数: Agv_ApplyBack
 * 功能: 按给定占空比后退(叠加倒车补偿)
 * 参数: percent - 基础占空比(%)
 */
static void Agv_ApplyBack(unsigned char percent)
{
	unsigned char left;
	unsigned char right;

	left  = Agv_Trim(percent, OPENLOOP_TRIM_L_BWD);
	right = Agv_Trim(percent, OPENLOOP_TRIM_R_BWD);

	Motor_SetSpeed(MOTOR_LEFT, right);
	Motor_SetSpeed(MOTOR_RIGHT, left);
	Motor_Backward();

	s_dutyLeft = left;
	s_dutyRight = right;
}

/*
 * 函数: Agv_ApplyTurnLeft
 * 功能: 实车左转: 左轮刹车, 右轮前进
 * 说明: 当前接线/映射下 Motor_TurnRight() 才是实车左转(AGV_TURN_SWAP_LR)
 */
static void Agv_ApplyTurnLeft(void)
{
	unsigned char duty = AGV_TURN_PERCENT;

	if (duty > MOTOR_TURN_PERCENT)
	{
		duty = MOTOR_TURN_PERCENT;
	}
	Motor_SetSpeed(MOTOR_LEFT, duty);
	Motor_SetSpeed(MOTOR_RIGHT, duty);
#if (AGV_TURN_SWAP_LR)
	Motor_TurnRight();              /* 实车左转 */
#else
	Motor_TurnLeft();
#endif
	s_dutyLeft = duty;
	s_dutyRight = duty;
}

/*
 * 函数: Agv_ApplyTurnRight
 * 功能: 实车右转: 右轮刹车, 左轮前进
 * 说明: 当前接线/映射下 Motor_TurnLeft() 才是实车右转(AGV_TURN_SWAP_LR)
 */
static void Agv_ApplyTurnRight(void)
{
	unsigned char duty = AGV_TURN_PERCENT;

	if (duty > MOTOR_TURN_PERCENT)
	{
		duty = MOTOR_TURN_PERCENT;
	}
	Motor_SetSpeed(MOTOR_LEFT, duty);
	Motor_SetSpeed(MOTOR_RIGHT, duty);
#if (AGV_TURN_SWAP_LR)
	Motor_TurnLeft();               /* 实车右转 */
#else
	Motor_TurnRight();
#endif
	s_dutyLeft = duty;
	s_dutyRight = duty;
}

/*
 * 函数: Agv_ApplyStop
 * 功能: 停车(退出自巡航/切换模式时使用)
 */
static void Agv_ApplyStop(void)
{
	Motor_Stop();
	s_dutyLeft = 0;
	s_dutyRight = 0;
}

/*
 * 函数: Agv_EnterState
 * 功能: 切换状态并立即下发对应电机动作
 * 参数: state - 目标状态(AGV_ST_*)
 *       nowMs - 当前毫秒计数
 */
static void Agv_EnterState(unsigned char state, unsigned int nowMs)
{
	s_state = state;
	s_stateMs = nowMs;

	switch (state)
	{
	case AGV_ST_CRUISE:
		Agv_ApplyForward();
		break;

	case AGV_ST_TURN_LEFT:
		Agv_ApplyTurnLeft();
		break;

	case AGV_ST_TURN_RIGHT:
		Agv_ApplyTurnRight();
		break;

	case AGV_ST_BACK:
		Agv_ApplyBack(AGV_BACK_PERCENT);
		break;

	default:
		Agv_ApplyStop();
		break;
	}
}

/*
 * 函数: Agv_SampleSensors
 * 功能: 采样左右红外避障并消抖
 * 说明: 原始电平需连续 AGV_SENSOR_CONFIRM 次与当前稳定值不同才更新,
 *       一次干扰或临界抖动不会立刻改变状态
 */
static void Agv_SampleSensors(void)
{
	unsigned char rawLeft;
	unsigned char rawRight;

	rawLeft = Obstacle_IsLeftBlocked();
	rawRight = Obstacle_IsRightBlocked();

	if (rawLeft == s_leftStable)
	{
		s_leftCnt = 0;
	}
	else if (++s_leftCnt >= AGV_SENSOR_CONFIRM)
	{
		s_leftStable = rawLeft;
		s_leftCnt = 0;
	}

	if (rawRight == s_rightStable)
	{
		s_rightCnt = 0;
	}
	else if (++s_rightCnt >= AGV_SENSOR_CONFIRM)
	{
		s_rightStable = rawRight;
		s_rightCnt = 0;
	}
}

/*
 * 函数: Agv_Init
 * 功能: 初始化避障传感器与状态机(电机保持停止)
 */
void Agv_Init(void)
{
	Obstacle_Init();

	s_state = AGV_ST_IDLE;
	s_stateMs = 0;
	s_lastStepMs = 0;
	s_dutyLeft = 0;
	s_dutyRight = 0;
	s_leftStable = 0;
	s_rightStable = 0;
	s_leftCnt = 0;
	s_rightCnt = 0;
	s_bothDir = 0;
}

/*
 * 函数: Agv_Start
 * 功能: 进入自巡航模式: 采样一次红外并按当前状态启动
 * 说明: 启动时直接采样作为初始稳定值, 若已有障碍立即避让
 */
void Agv_Start(void)
{
	unsigned int now;

	now = Tick_GetMs();
	s_lastStepMs = now;
	s_bothDir = 0;

	s_leftStable = Obstacle_IsLeftBlocked();
	s_rightStable = Obstacle_IsRightBlocked();
	s_leftCnt = 0;
	s_rightCnt = 0;

	if (s_leftStable && s_rightStable)
	{
		Agv_EnterState(AGV_ST_BACK, now);
	}
	else if (s_rightStable)
	{
		Agv_EnterState(AGV_ST_TURN_LEFT, now);
	}
	else if (s_leftStable)
	{
		Agv_EnterState(AGV_ST_TURN_RIGHT, now);
	}
	else
	{
		Agv_EnterState(AGV_ST_CRUISE, now);
	}
}

/*
 * 函数: Agv_Stop
 * 功能: 退出自巡航模式: 停车并复位状态
 */
void Agv_Stop(void)
{
	s_state = AGV_ST_IDLE;
	Agv_ApplyStop();
}

/*
 * 函数: Agv_UpdateCruise
 * 功能: 直行状态更新: 根据两侧红外决定保持直行/转弯/后退
 * 参数: nowMs - 当前毫秒计数
 */
static void Agv_UpdateCruise(unsigned int nowMs)
{
	if (s_leftStable && s_rightStable)
	{
		Agv_EnterState(AGV_ST_BACK, nowMs);
	}
	else if (s_rightStable)
	{
		Agv_EnterState(AGV_ST_TURN_LEFT, nowMs);
	}
	else if (s_leftStable)
	{
		Agv_EnterState(AGV_ST_TURN_RIGHT, nowMs);
	}
}

/*
 * 函数: Agv_UpdateTurnLeft
 * 功能: 实车左转状态更新(触发原因: 右侧有障碍)
 * 参数: nowMs    - 当前毫秒计数
 *       elapsed  - 进入当前状态后经过的毫秒数
 */
static void Agv_UpdateTurnLeft(unsigned int nowMs, unsigned int elapsed)
{
	if (s_leftStable && s_rightStable)
	{
		/* 两侧都挡: 至少转满最短时间, 仍挡着就后退找空间 */
		if (elapsed >= AGV_TURN_MIN_MS)
		{
			Agv_EnterState(AGV_ST_BACK, nowMs);
		}
	}
	else if (s_leftStable)
	{
		/* 左侧反而出现障碍, 改为向右转 */
		Agv_EnterState(AGV_ST_TURN_RIGHT, nowMs);
	}
	else if (!s_rightStable && elapsed >= AGV_TURN_MIN_MS)
	{
		/* 原障碍侧(右)已清除且已转够最短时间 -> 回直行 */
		Agv_EnterState(AGV_ST_CRUISE, nowMs);
	}
	else if (elapsed >= AGV_TURN_MAX_MS)
	{
		/* 超时保护: 先退一点重新判断, 避免传感器异常时一直转圈 */
		Agv_EnterState(AGV_ST_BACK, nowMs);
	}
}

/*
 * 函数: Agv_UpdateTurnRight
 * 功能: 实车右转状态更新(触发原因: 左侧有障碍)
 * 参数: nowMs    - 当前毫秒计数
 *       elapsed  - 进入当前状态后经过的毫秒数
 */
static void Agv_UpdateTurnRight(unsigned int nowMs, unsigned int elapsed)
{
	if (s_leftStable && s_rightStable)
	{
		if (elapsed >= AGV_TURN_MIN_MS)
		{
			Agv_EnterState(AGV_ST_BACK, nowMs);
		}
	}
	else if (s_rightStable)
	{
		/* 右侧反而出现障碍, 改为向左转 */
		Agv_EnterState(AGV_ST_TURN_LEFT, nowMs);
	}
	else if (!s_leftStable && elapsed >= AGV_TURN_MIN_MS)
	{
		/* 原障碍侧(左)已清除且已转够最短时间 -> 回直行 */
		Agv_EnterState(AGV_ST_CRUISE, nowMs);
	}
	else if (elapsed >= AGV_TURN_MAX_MS)
	{
		Agv_EnterState(AGV_ST_BACK, nowMs);
	}
}

/*
 * 函数: Agv_UpdateBack
 * 功能: 后退状态更新: 退满 AGV_BACK_MS 后重新按红外状态决策
 * 参数: nowMs    - 当前毫秒计数
 *       elapsed  - 进入后退状态后经过的毫秒数
 * 说明: 两侧仍都挡时左右交替尝试转弯, 避免在墙角来回卡死
 */
static void Agv_UpdateBack(unsigned int nowMs, unsigned int elapsed)
{
	if (elapsed < AGV_BACK_MS)
	{
		return;
	}

	if (s_leftStable && s_rightStable)
	{
		if (s_bothDir == 0)
		{
			s_bothDir = 1;
			Agv_EnterState(AGV_ST_TURN_LEFT, nowMs);
		}
		else
		{
			s_bothDir = 0;
			Agv_EnterState(AGV_ST_TURN_RIGHT, nowMs);
		}
	}
	else if (s_rightStable)
	{
		Agv_EnterState(AGV_ST_TURN_LEFT, nowMs);
	}
	else if (s_leftStable)
	{
		Agv_EnterState(AGV_ST_TURN_RIGHT, nowMs);
	}
	else
	{
		Agv_EnterState(AGV_ST_CRUISE, nowMs);
	}
}

/*
 * 函数: Agv_Update
 * 功能: 自巡航避障状态机周期更新
 * 说明: 主循环每次循环调用, 内部每 AGV_STEP_MS(10ms) 执行一步, 非阻塞
 */
void Agv_Update(unsigned int nowMs)
{
	unsigned int elapsed;

	if (s_state == AGV_ST_IDLE)
	{
		return;
	}

	if ((unsigned int)(nowMs - s_lastStepMs) < AGV_STEP_MS)
	{
		return;
	}
	s_lastStepMs = nowMs;

	Agv_SampleSensors();
	elapsed = (unsigned int)(nowMs - s_stateMs);

	switch (s_state)
	{
	case AGV_ST_CRUISE:
		Agv_UpdateCruise(nowMs);
		break;

	case AGV_ST_TURN_LEFT:
		Agv_UpdateTurnLeft(nowMs, elapsed);
		break;

	case AGV_ST_TURN_RIGHT:
		Agv_UpdateTurnRight(nowMs, elapsed);
		break;

	case AGV_ST_BACK:
		Agv_UpdateBack(nowMs, elapsed);
		break;

	default:
		break;
	}
}

/*
 * 函数: Agv_GetDutyLeft
 * 功能: 返回当前下发给实车左轮的占空比(0~100)
 */
unsigned char Agv_GetDutyLeft(void)
{
	return s_dutyLeft;
}

/*
 * 函数: Agv_GetDutyRight
 * 功能: 返回当前下发给实车右轮的占空比(0~100)
 */
unsigned char Agv_GetDutyRight(void)
{
	return s_dutyRight;
}

/*
 * 函数: Agv_GetState
 * 功能: 返回当前状态机状态编号(0~4), 供 LCD 调试显示
 */
unsigned char Agv_GetState(void)
{
	return s_state;
}
