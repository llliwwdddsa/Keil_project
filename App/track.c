/*
 * track.c - 循迹模式状态机(两路红外, 参考厂家"4、智能小车巡黑线参考源程序")
 * 硬件: 左右循迹传感器(P3.6 左 / P3.7 右, 见 Common/board_config.h)
 *       L293D 电机驱动(Drivers/motor) + 1ms 时基(Common/tick)
 *
 * 启动方式:
 *   蓝牙发 MODE=2 后立即按当前传感器状态起步(直行/左转/右转);
 *   切回模式 0/1 或 Track_Stop 即停车。
 *
 * 设计说明(参考厂家例程并改进):
 *   厂家例程: 两路都白(0,0)直行; 左路压黑线(1,0)左转; 右路压线(0,1)右转;
 *             两边都压线(1,1)未处理(保持上一次动作)。
 *   本项目:
 *     1) 每 5ms 采样; 压到黑线(0->1)连续 2 次(10ms)确认防抖,
 *        离开黑线(1->0)立即生效, 避免转过头导致左右来回扭;
 *     2) 左/右转用单轮停+外轮前进的柔和差速(内轮停、外轮 60%),
 *        比原地反转柔和, 减少过冲和原地摆动;
 *     3) 直行 55% 按 OPENLOOP_TRIM_* 补偿偏慢轮(接近厂家 10/20 档, 太低会一抽一抽);
 *     4) 两路都压黑线(十字/宽黑区)固定直行, 不沿用上一次转向,
 *        防止一直原地打转。
 *
 * 与其它功能隔离:
 *   - 仅模式 2 运行(主循环调用 Track_Update), 其它模式下不执行;
 *   - 循迹传感器接 P3.6/P3.7(普通 IO), 与测速码盘 P3.2/P3.3 完全独立;
 *     不再关闭测速外部中断, 也不需要在码盘/循迹之间换线;
 *   - 不操作定时器/舵机/超声波; 电机 PWM 仍由 Timer0 统一产生;
 *   - 切换模式时 Car_SetMode 先调用 Track_Stop 停车, 不会带着循迹动作
 *     切到其它模式。
 */

#include "board_config.h"
#include "track.h"
#include "track_sensor.h"
#include "motor.h"
#include "tick.h"

/* ---------- 可调参数 ---------- */
#define TRACK_STRAIGHT_PERCENT   55     /* 直行占空比(%): 与厂家 10/20 档一致; 低于约50%会因L293D压降+电机死区一抽一抽 */
#define TRACK_TURN_PERCENT       60     /* 转向外轮占空比(%): 内轮停, 外轮前进 */
#define TRACK_STEP_MS            5      /* 控制步进周期(ms) */
#define TRACK_SENSOR_CONFIRM     2      /* 压线(0->1)确认次数(2*5ms=10ms); 离开立即生效 */

/* ---------- 状态定义(同时用于 LCD 显示) ---------- */
#define TRACK_ST_IDLE      0
#define TRACK_ST_STRAIGHT  1
#define TRACK_ST_LEFT      2
#define TRACK_ST_RIGHT     3

/* 状态与计数全部放 idata: 当前 DATA 可直接寻址区已占满 */
static unsigned char idata s_state = TRACK_ST_IDLE;
static unsigned int  idata s_lastStepMs = 0;
static unsigned char idata s_leftStable = 0;
static unsigned char idata s_rightStable = 0;
static unsigned char idata s_leftCnt = 0;
static unsigned char idata s_rightCnt = 0;

/*
 * 函数: Track_Trim
 * 功能: 给基础占空比叠加补偿并限幅到 0~100(与 main.c/agv.c 一致)
 * 参数: percent - 基础占空比(%)
 *       trim    - 补偿百分点(正数加快, 负数减慢)
 * 返回: 限幅后的占空比(%)
 */
static unsigned char Track_Trim(unsigned char percent, int trim)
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
 * 函数: Track_TurnDuty
 * 功能: 取原地差速转向时两轮的占空比(不超过 MOTOR_TURN_PERCENT)
 */
static unsigned char Track_TurnDuty(void)
{
	unsigned char duty = TRACK_TURN_PERCENT;

	if (duty > MOTOR_TURN_PERCENT)
	{
		duty = MOTOR_TURN_PERCENT;
	}
	return duty;
}

/*
 * 函数: Track_ApplyStraight
 * 功能: 直行: 按实车左右补偿后低速前进
 * 说明: 通道映射与 main.c/agv.c 一致(逻辑 LEFT=实车右轮, RIGHT=实车左轮)
 */
static void Track_ApplyStraight(void)
{
	unsigned char left;
	unsigned char right;

	left  = Track_Trim(TRACK_STRAIGHT_PERCENT, OPENLOOP_TRIM_L_FWD);
	right = Track_Trim(TRACK_STRAIGHT_PERCENT, OPENLOOP_TRIM_R_FWD);

	Motor_SetSpeed(MOTOR_LEFT, right);
	Motor_SetSpeed(MOTOR_RIGHT, left);
	Motor_Forward();
}

/*
 * 函数: Track_ApplyTurn
 * 功能: 按状态执行柔和差速转向(内轮停转, 外轮按占空比前进)
 * 参数: state - TRACK_ST_LEFT 或 TRACK_ST_RIGHT
 */
static void Track_ApplyTurn(unsigned char state)
{
	unsigned char duty;

	duty = Track_TurnDuty();
	Motor_SetSpeed(MOTOR_LEFT, duty);
	Motor_SetSpeed(MOTOR_RIGHT, duty);
	if (state == TRACK_ST_LEFT)
	{
		Motor_TurnLeft();
	}
	else
	{
		Motor_TurnRight();
	}
}

/*
 * 函数: Track_ApplyState
 * 功能: 切换状态并立即下发对应电机动作
 * 参数: state - TRACK_ST_*
 */
static void Track_ApplyState(unsigned char state)
{
	s_state = state;

	if (state == TRACK_ST_STRAIGHT)
	{
		Track_ApplyStraight();
	}
	else if (state == TRACK_ST_LEFT || state == TRACK_ST_RIGHT)
	{
		Track_ApplyTurn(state);
	}
	else
	{
		Motor_Stop();
	}
}

/*
 * 函数: Track_Decide
 * 功能: 根据消抖后的两路传感器状态决定目标状态
 * 返回: TRACK_ST_*
 */
static unsigned char Track_Decide(void)
{
	if (s_leftStable && !s_rightStable)
	{
		return TRACK_ST_LEFT;       /* 左路压线 -> 左转 */
	}
	if (s_rightStable && !s_leftStable)
	{
		return TRACK_ST_RIGHT;      /* 右路压线 -> 右转 */
	}
	return TRACK_ST_STRAIGHT;       /* 两路都未压线(居中)或都压线(十字) */
}

/*
 * 函数: Track_Init
 * 功能: 初始化循迹传感器引脚与状态机(不启动电机)
 */
void Track_Init(void)
{
	TrackSensor_Init();
	s_state = TRACK_ST_IDLE;
	s_lastStepMs = 0;
	s_leftStable = 0;
	s_rightStable = 0;
	s_leftCnt = 0;
	s_rightCnt = 0;
}

/*
 * 函数: Track_Start
 * 功能: 进入循迹模式: 立即按当前传感器状态启动
 * 说明: 启动时直接采原始电平, 不走 10ms 消抖, 避免起步延迟;
 *       调用前 Car_SetMode 已先停住旧模式动作
 */
void Track_Start(void)
{
	unsigned int now;
	unsigned char state;

	now = Tick_GetMs();
	TrackSensor_Init();

	s_lastStepMs = now;
	s_leftCnt = 0;
	s_rightCnt = 0;
	s_leftStable = TrackSensor_IsLeftOnLine();
	s_rightStable = TrackSensor_IsRightOnLine();

	state = Track_Decide();
	Track_ApplyState(state);
}

/*
 * 函数: Track_Stop
 * 功能: 退出循迹模式: 停车并复位循迹状态(测速中断不受影响)
 */
void Track_Stop(void)
{
	s_state = TRACK_ST_IDLE;
	s_leftStable = 0;
	s_rightStable = 0;
	s_leftCnt = 0;
	s_rightCnt = 0;
	Motor_Stop();
}

/*
 * 函数: Track_Update
 * 功能: 循迹状态机周期更新(5ms 步进, 进入转向消抖)
 * 参数: nowMs - 当前毫秒计数(Tick_GetMs())
 * 说明: 每 5ms 采样两路红外; 压线(0->1)连续 2 次(10ms)确认, 离开(1->0)
 *       立即生效, 防转过头左右摆动; 只有状态变化才重新下发电机动作
 */
void Track_Update(unsigned int nowMs)
{
	unsigned char rawLeft;
	unsigned char rawRight;
	unsigned char state;

	if (s_state == TRACK_ST_IDLE)
	{
		return;
	}
	if ((unsigned int)(nowMs - s_lastStepMs) < TRACK_STEP_MS)
	{
		return;
	}
	s_lastStepMs = nowMs;

	rawLeft = TrackSensor_IsLeftOnLine();
	rawRight = TrackSensor_IsRightOnLine();

	if (rawLeft == s_leftStable)
	{
		s_leftCnt = 0;
	}
	else if (rawLeft == 0)
	{
		s_leftStable = 0;           /* 离开黑线立即响应, 不等到消抖结束 */
		s_leftCnt = 0;
	}
	else if (++s_leftCnt >= TRACK_SENSOR_CONFIRM)
	{
		s_leftStable = 1;
		s_leftCnt = 0;
	}

	if (rawRight == s_rightStable)
	{
		s_rightCnt = 0;
	}
	else if (rawRight == 0)
	{
		s_rightStable = 0;          /* 离开黑线立即响应 */
		s_rightCnt = 0;
	}
	else if (++s_rightCnt >= TRACK_SENSOR_CONFIRM)
	{
		s_rightStable = 1;
		s_rightCnt = 0;
	}

	state = Track_Decide();
	if (state != s_state)
	{
		Track_ApplyState(state);
	}
}

/*
 * 函数: Track_GetState
 * 功能: 取当前循迹状态号(供 LCD 显示)
 */
unsigned char Track_GetState(void)
{
	return s_state;
}

/*
 * 函数: Track_GetDutyLeft
 * 功能: 取当前下发的实车左轮占空比(供 LCD 显示)
 */
unsigned char Track_GetDutyLeft(void)
{
	if (s_state == TRACK_ST_IDLE)
	{
		return 0;
	}
	if (s_state == TRACK_ST_LEFT || s_state == TRACK_ST_RIGHT)
	{
		return Track_TurnDuty();
	}
	return Track_Trim(TRACK_STRAIGHT_PERCENT, OPENLOOP_TRIM_L_FWD);
}

/*
 * 函数: Track_GetDutyRight
 * 功能: 取当前下发的实车右轮占空比(供 LCD 显示)
 */
unsigned char Track_GetDutyRight(void)
{
	if (s_state == TRACK_ST_IDLE)
	{
		return 0;
	}
	if (s_state == TRACK_ST_LEFT || s_state == TRACK_ST_RIGHT)
	{
		return Track_TurnDuty();
	}
	return Track_Trim(TRACK_STRAIGHT_PERCENT, OPENLOOP_TRIM_R_FWD);
}
