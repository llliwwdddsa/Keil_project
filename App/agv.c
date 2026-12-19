/*
 * agv.c - 自巡航避障状态机(红外为主 + 持续前向测距 + 交替振荡识别 + 舵机兜底)
 * 硬件: 左右红外避障(P3.5/P3.4, 低电平=障碍, 见 board_config.h)
 *       HC-SR04(P2.1 Trig / P2.0 Echo) + 云台舵机(P2.7, 平时回中)
 *       L293D 电机驱动(Drivers/motor) + 1ms 时基(Common/tick)
 * 分层: 应用层业务逻辑, 不直接操作引脚(只调用驱动接口)
 *
 * 设计目标:
 *   1) 红外为主, 单侧障碍快速转弯, 转弯锁定防止扫到侧墙抖动;
 *   2) 前向超声波持续(100ms 周期)、完全非阻塞测距, 只在双灯确认/振荡/后退时用;
 *   3) 解决 V 型角: 左右交替转时两灯不会同时稳定亮, 所以单独识别"左右交替",
 *      且前距连续确认小 -> 后退直到前方拉开(或最长 1s), 而不是左右来回摆;
 *   4) 舵机扫描仍只做持续卡死的兜底, 平时保持中位, 有 5s 冷却;
 *   5) 转弯堵转保护: 利用测速码盘累计脉冲, 只在 TURN/ASSIST 转弯状态检测;
 *      TURN 两轮合计 400ms 无变化、ASSIST 300ms 无变化(覆盖 350ms V 角小转),
 *      且运行中见过码盘脉冲, 判堵转 -> 退出转弯,
 *      按每轮约 10 脉冲(约10cm, 最长 900ms)定距后退 -> 按红外选方向再转,
 *      绝不直接直行; 不依赖超声波前距(低矮障碍可能测不到);
 *      AGV_STALL_DETECT_ENABLE=0 可一键关闭, 退回原 1500ms 超时保护。
 *
 * 状态机(每 10ms 步进一次, 非阻塞):
 *   红外采样连续 AGV_SENSOR_CONFIRM(3) 次一致才更新稳定值(消抖 30ms)。
 *   前向测距在 Agv_Update 每次调用时由 Agv_ServiceUltrasonic 轮询/启动,
 *   每 100ms 启动一次; 结果合格则更新 s_frontDist / s_frontNearCnt。
 *
 *   状态             动作                            转移条件
 *   IDLE             停车                            仅 Agv_Start/Stop
 *   CRUISE           直行 55%                        单侧红外 -> StartAvoidTurn 进入 TURN_LEFT/RIGHT
 *                    两侧红外 -> 连续稳定 15 步(150ms)后用最近前距验证:
 *                      前距明确 >25cm -> 判为误触发, 800ms 冷却继续直行(最多忽略 2 次)
 *                      连续忽略超限仍双灯挡 -> 停车舵机扫描两侧确认(防低矮障碍)
 *                      前距 <=25cm 或无效 -> BACK(前距可清则退够最短即出)
 *   TURN_LEFT        实车左转 60%(右轮刹/左轮进)    前 300ms 锁定忽略传感器变化;
 *   TURN_RIGHT       实车右转 60%(镜像)             锁定期后原障碍侧清除 -> CRUISE;
 *                                                     两侧都挡 -> BACK;
 *                                                     单侧一直不清 -> 1500ms 后 BACK
 *                    两侧脱困长转(s_turnEscape=1,    固定锁 600ms 后:
 *                    s_turnLockMs=600)                  两侧仍挡 -> BACK, 否则 -> CRUISE
 *   BACK             后退 50%; 至少执行 450ms,      除最短时间外, 满足以下之一才结束:
 *                    之后继续退到前距 >=35cm 或       前距 >=35cm(有效且新鲜) / 前距无效且
 *                    总时长 >=1000ms                   两侧红外全清 / 达到 1000ms 上限;
 *                                                     结束再按红外/前距决策:
 *                                                       仅右挡 -> TURN_LEFT; 仅左挡 -> TURN_RIGHT
 *                                                       都无 -> CRUISE
 *                                                       两侧仍挡 -> 前距明确 >25cm 则回 CRUISE+冷却,
 *                                                         否则左右交替 600ms 长转脱困
 *   SCAN_LEFT        卡死兜底: 刹车, 舵机左转,      350ms 稳定后启动非阻塞测距,
 *                    测完转 SCAN_RIGHT                  结果到达后转右侧(测量有 200ms 超时保护)
 *   SCAN_RIGHT       舵机右转, 等 350ms 后测距       测完 -> 舵机回中 -> 按距离决策:
 *                                                       两侧都 <20cm -> ASSIST_BACK
 *                                                       否则 -> 距离大的一侧 ASSIST_LEFT/RIGHT
 *   ASSIST_LEFT/RIGHT 固定小角度转弯 60%, 550ms       到时 -> CRUISE
 *   ASSIST_BACK      后退 50%, 550ms                  到时 -> CRUISE
 *
 * 左右交替振荡识别(Agv_StartAvoidTurn):
 *   每次因单侧红外进入 TURN_LEFT/RIGHT 时记录方向和时间;
 *   若 1.5s 内方向与上次相反 -> s_oscCount++, 同方向/超时 -> 清零;
 *   s_oscCount 达到 2 次判为振荡:
 *     最近前距连续 2 次 <=25cm 且结果新鲜 -> BACK(后退脱离 V 角);
 *       后退完成后不直行(避免又开回 V 角), 按"哪侧有障碍背离哪侧, 否则延续
 *       最后转弯方向"做 AGV_V_TURN_MS(350ms, 约30度)小角度转向, 再回直行;
 *     否则 -> 本次转弯直接作为 600ms 脱困长转, 跳出左右交替。
 *
 * 卡死兜底(Agv_Update 内):
 *   仅在 CRUISE/TURN_LEFT/TURN_RIGHT/BACK 中、两侧红外同时稳定且不在双灯冷却期
 *   时累计 s_stuckSteps; 连续 2s 后:
 *     前距明确 >25cm -> 判为误触发, 回 CRUISE 并进入双灯冷却;
 *     前距 <=25cm 或无效 -> 记录扫描时间(5s 冷却) -> 停车进入 SCAN_LEFT。
 *
 * 物理映射说明:
 *   - 转向映射 AGV_TURN_SWAP_LR: 0=正常(Motor_TurnLeft=实车左转), 当前 0;
 *   - 左右红外若实测相反, 改 board_config.h 的 OBSTACLE_SWAP_LR;
 *   - 舵机左右若相反, 改 board_config.h 的 SERVO_SWAP_LR;
 *   - 直行/后退开环补偿与 main.c 一致(按实车左/右算占空比再交叉赋给逻辑通道)。
 */

#include "board_config.h"
#include "agv.h"
#include "motor.h"
#include "obstacle.h"
#include "servo.h"
#include "ultrasonic.h"
#include "encoder.h"
#include "tick.h"

/* ---------- 可调参数 ---------- */
#define AGV_SPEED_PERCENT        55     /* 自巡航直行占空比(%) */
#define AGV_TURN_PERCENT         60     /* 避障转弯外侧轮占空比(%, 原50偏低, L293D压降/负载下可能转不动) */
#define AGV_BACK_PERCENT         50     /* 后退占空比(%) */
#define AGV_ASSIST_BACK_PERCENT  50     /* 舵机辅助后退占空比(%) */

#define AGV_STEP_MS              10     /* 状态机步进周期(ms) */
#define AGV_SENSOR_CONFIRM       3      /* 红外连续确认次数(30ms 消抖) */

#define AGV_TURN_MIN_MS          300    /* 单侧转弯最短/锁定时间(ms) */
#define AGV_TURN_MAX_MS          1500   /* 单侧转弯最长时间(ms), 超时先退 */
#define AGV_ESCAPE_TURN_MS       600    /* 两侧脱困/跳出交替的长转时间(ms) */
#define AGV_BACK_MIN_MS          450    /* 后退最短时间(ms) */
#define AGV_BACK_MAX_MS          1000   /* 后退最长时间(ms), 后方无传感器需限时 */

#define AGV_FRONT_PERIOD_MS      100    /* 前向超声波测距周期(ms) */
#define AGV_FRONT_NEAR_CM        25     /* 前距 <=此值认为前方确实近(cm) */
#define AGV_FRONT_CLEAR_CM       35     /* 后退时前距 >=此值认为已拉开(cm, 迟滞) */
#define AGV_FRONT_NEAR_CONFIRM   2      /* 连续 2 次前距近才确认 V 角/真障碍 */
#define AGV_FRONT_STALE_MS       300    /* 前距结果超过此时间视为过期(ms) */

#define AGV_BOTH_CONFIRM_STEPS   15     /* 两灯连续 15 步(150ms)才用前距验证 */
#define AGV_BOTH_IGNORE_STEPS    80     /* 判定误触发后忽略双灯 80 步(800ms) */
#define AGV_BOTH_IGNORE_MAX      2      /* 双灯连续误触发最多忽略次数, 超过后强制舵机扫描确认 */

#define AGV_OSC_WINDOW_MS        1500   /* 左右反向转弯统计时间窗(ms) */
#define AGV_OSC_REVERSALS        2      /* 窗口内反向 2 次判为交替振荡 */

#define AGV_STALL_DETECT_ENABLE  1      /* 1=启用转弯堵转检测(需测速码盘正常, 0=关闭) */
#define AGV_STALL_TIMEOUT_MS     400    /* TURN 转弯中两轮合计脉冲 400ms 无变化判堵转 */
#define AGV_STALL_ASSIST_TIMEOUT_MS 300 /* ASSIST 辅助转 300ms 无脉冲判堵转(需小于 V 角小转 350ms) */
#define AGV_STALL_BACK_PULSES    10     /* 堵转后退距离(每轮约脉冲数, 约10cm) */
#define AGV_STALL_BACK_MAX_MS    900    /* 堵转后退最长时间(ms), 防无脉冲时一直退 */

#define AGV_STUCK_STEPS          200    /* 双灯持续 200 步(2000ms)算卡住 */
#define AGV_SCAN_COOLDOWN_MS     5000   /* 舵机扫描冷却时间(ms) */
#define AGV_SERVO_SETTLE_MS      350    /* 舵机转到位等待时间(ms) */
#define AGV_SCAN_TIMEOUT_MS      200    /* 扫描测距超时(ms), 防模块异常卡在扫描 */
#define AGV_SIDE_MIN_CM          20     /* 扫描侧 >=此值可走, 都小于则后退 */
#define AGV_ASSIST_TURN_MS       550    /* 扫描后小角度转弯持续时间(ms) */
#define AGV_ASSIST_BACK_MS       550    /* 扫描后后退时间(ms) */
#define AGV_V_TURN_MS            350    /* V 角后退结束后的小角度转向时间(ms, 约30度) */
#define AGV_V_TURN_MAX_REPEAT    2      /* 小转后两侧仍挡时最多连续再小转次数(每次350ms) */

/* ---------- 状态定义(同时用于 LCD 显示) ---------- */
#define AGV_ST_IDLE           0
#define AGV_ST_CRUISE         1     /* 直行 */
#define AGV_ST_TURN_LEFT      2     /* 实车左转(右侧有障碍) */
#define AGV_ST_TURN_RIGHT     3     /* 实车右转(左侧有障碍) */
#define AGV_ST_BACK           4     /* 后退(两侧障碍/V 角脱离) */
#define AGV_ST_SCAN_LEFT      5     /* 卡死兜底: 停车, 舵机向左测距 */
#define AGV_ST_SCAN_RIGHT     6     /* 卡死兜底: 舵机向右测距 */
#define AGV_ST_ASSIST_LEFT    7     /* 扫描后小角度左转 */
#define AGV_ST_ASSIST_RIGHT   8     /* 扫描后小角度右转 */
#define AGV_ST_ASSIST_BACK    9     /* 扫描后两侧都近, 后退 */

/* ---------- 非阻塞超声波用途 ---------- */
#define AGV_US_NONE           0
#define AGV_US_FRONT          1     /* 周期前向测距 */
#define AGV_US_SCAN_LEFT      2     /* 扫描左侧 */
#define AGV_US_SCAN_RIGHT     3     /* 扫描右侧 */

static unsigned char s_state = AGV_ST_IDLE;
static unsigned int idata s_stateMs = 0;         /* 进入当前状态的时间 */
static unsigned int idata s_lastStepMs = 0;      /* 上次状态机步进时间 */
static unsigned char s_dutyLeft = 0;        /* 实车左轮占空比(显示用) */
static unsigned char s_dutyRight = 0;       /* 实车右轮占空比(显示用) */

static unsigned char s_leftStable = 0;      /* 消抖后的左侧红外: 1=有障碍 */
static unsigned char s_rightStable = 0;     /* 消抖后的右侧红外 */
static unsigned char s_leftCnt = 0;
static unsigned char s_rightCnt = 0;

static unsigned int  s_turnLockMs = AGV_TURN_MIN_MS; /* 当前转弯锁定时间 */
static unsigned char s_turnEscape = 0;      /* 1=两侧脱困长转(到时即重判) */
static unsigned char s_escapeDir = 0;       /* 脱困长转方向: 0=左 1=右 */

static unsigned char s_bothCnt = 0;         /* 两灯连续稳定步数 */
static unsigned char s_bothIgnoreSteps = 0; /* 双灯误判冷却剩余步数 */
static unsigned char s_bothIgnoreCount = 0; /* 连续误触发忽略次数(超过上限强制扫描) */
static unsigned char s_stuckSteps = 0;      /* 双灯持续累计步数 */

static unsigned int idata s_lastScanMs = 0;      /* 上次舵机扫描开始时间 */
static unsigned char s_scanDone = 0;        /* 1=已扫过, s_lastScanMs 有效 */
static unsigned char s_scanMeasured = 0;    /* 当前扫描位置是否已测距 */
static unsigned char s_scanStarted = 0;     /* 当前扫描位置是否已启动测距 */
static unsigned char s_distLeft = ULTRASONIC_DIST_FAR;
static unsigned char s_distRight = ULTRASONIC_DIST_FAR;

static unsigned char s_usPurpose = AGV_US_NONE; /* 当前非阻塞测距用途 */
static unsigned int idata s_lastFrontStartMs = 0;    /* 上次启动前向测距的时间 */
static unsigned char s_frontDist = ULTRASONIC_DIST_FAR; /* 最近一次前向测距 */
static unsigned int idata s_frontResultMs = 0;       /* 最近一次前向测距完成时间 */
static unsigned char s_frontNearCnt = 0;        /* 连续前距 <= NEAR 的次数 */

static unsigned char s_lastTurnDir = 0;     /* 上次避障转弯: 0=无 1=左 2=右 */
static unsigned int idata s_lastTurnMs = 0;      /* 上次避障转弯进入时间 */
static unsigned char s_oscCount = 0;        /* 时间窗内左右反向次数 */

static unsigned char s_backFromV = 0;       /* 1=本次后退是 V 角振荡触发 */
static unsigned char s_vEscapeDir = 0;      /* V 角脱困小转方向: 1=左 2=右 */
static unsigned int idata s_assistMs = AGV_ASSIST_TURN_MS; /* 当前辅助转持续时间(ms) */
static unsigned char s_vTurnActive = 0;     /* 1=当前辅助转是 V 角脱困小转 */
static unsigned char s_vTurnRepeats = 0;    /* V 角小转后两侧仍挡的续转次数 */

static unsigned int idata s_encLastTotal = 0;    /* 上次两轮脉冲合计(健康/堵转检测) */
static unsigned char s_encoderSeen = 0;     /* 1=运行中见过码盘脉冲(测速已接) */
static unsigned int idata s_stallLastCount = 0;  /* 转弯中上次两轮脉冲合计 */
static unsigned int idata s_stallLastChangeMs = 0; /* 上次脉冲变化时间 */
static unsigned char s_backFromStall = 0;   /* 1=本次后退是转弯堵转触发 */
static unsigned char s_stallTurnDir = 0;    /* 堵转前转弯方向: 1=左 2=右 */
static unsigned int idata s_stallBackStart = 0;  /* 堵转后退起点脉冲合计 */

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
	Motor_TurnRight();
#else
	Motor_TurnLeft();
#endif
	s_dutyLeft = duty;
	s_dutyRight = duty;
}

/*
 * 函数: Agv_ApplyTurnRight
 * 功能: 实车右转: 右轮刹车, 左轮前进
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
	Motor_TurnLeft();
#else
	Motor_TurnRight();
#endif
	s_dutyLeft = duty;
	s_dutyRight = duty;
}

/*
 * 函数: Agv_ApplyStop
 * 功能: 停车滑行(退出模式时使用)
 */
static void Agv_ApplyStop(void)
{
	Motor_Stop();
	s_dutyLeft = 0;
	s_dutyRight = 0;
}

/*
 * 函数: Agv_ApplyBrake
 * 功能: 刹车制动(舵机扫描测距时保持车身不动)
 */
static void Agv_ApplyBrake(void)
{
	Motor_Brake();
	s_dutyLeft = 0;
	s_dutyRight = 0;
}

/*
 * 函数: Agv_EnterState
 * 功能: 切换状态并立即下发对应电机/舵机动作
 * 参数: state - 目标状态(AGV_ST_*)
 *       nowMs - 当前毫秒计数
 */
static void Agv_EnterState(unsigned char state, unsigned int nowMs)
{
	s_state = state;
	s_stateMs = nowMs;

	/* 进入转弯/辅助转弯状态时记录码盘脉冲基线, 用于堵转检测 */
	if (state == AGV_ST_TURN_LEFT || state == AGV_ST_TURN_RIGHT ||
		state == AGV_ST_ASSIST_LEFT || state == AGV_ST_ASSIST_RIGHT)
	{
		s_stallLastCount = Encoder_GetPulseCount(ENC_LEFT) +
			Encoder_GetPulseCount(ENC_RIGHT);
		s_stallLastChangeMs = nowMs;
	}

	switch (state)
	{
	case AGV_ST_CRUISE:
		Agv_ApplyForward();
		s_bothCnt = 0;
		s_bothIgnoreCount = 0;
		s_turnEscape = 0;
		s_vTurnActive = 0;
		s_vTurnRepeats = 0;
		break;

	case AGV_ST_TURN_LEFT:
		Agv_ApplyTurnLeft();
		break;

	case AGV_ST_TURN_RIGHT:
		Agv_ApplyTurnRight();
		break;

	case AGV_ST_BACK:
		s_backFromV = 0;            /* 默认非 V 角/堵转后退, 调用者随后按原因置 1 */
		s_backFromStall = 0;
		Agv_ApplyBack(AGV_BACK_PERCENT);
		break;

	case AGV_ST_SCAN_LEFT:
		Agv_ApplyBrake();
		Servo_SetPosition(SERVO_POS_LEFT);
		s_scanMeasured = 0;
		s_scanStarted = 0;
		/* 扫描可能打断 V 角/堵转后退, 清掉原因标志防后续误用 */
		s_backFromV = 0;
		s_backFromStall = 0;
		s_turnEscape = 0;
		break;

	case AGV_ST_SCAN_RIGHT:
		Agv_ApplyBrake();
		Servo_SetPosition(SERVO_POS_RIGHT);
		s_scanMeasured = 0;
		s_scanStarted = 0;
		break;

	case AGV_ST_ASSIST_LEFT:
		Agv_ApplyTurnLeft();
		break;

	case AGV_ST_ASSIST_RIGHT:
		Agv_ApplyTurnRight();
		break;

	case AGV_ST_ASSIST_BACK:
		Agv_ApplyBack(AGV_ASSIST_BACK_PERCENT);
		break;

	default:
		Agv_ApplyStop();
		break;
	}
}

/*
 * 函数: Agv_SampleSensors
 * 功能: 采样左右红外避障并消抖
 * 说明: 原始电平需连续 AGV_SENSOR_CONFIRM(3) 次与当前稳定值不同才更新,
 *       过滤环境光/临界抖动造成的瞬时误亮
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
 * 函数: Agv_FrontFar
 * 功能: 判断最近前距是否"明确有距离"(用来排除红外误触发)
 * 参数: nowMs - 当前毫秒计数(用于判断测距结果是否新鲜)
 * 返回: 1=有新鲜有效结果且 > AGV_FRONT_NEAR_CM; 0=近/无回波/过期
 * 说明: 255(无回波/未接)和过期值不视为明确远, 按安全优先仍当障碍处理
 */
static unsigned char Agv_FrontFar(unsigned int nowMs)
{
	if (s_frontDist == ULTRASONIC_DIST_FAR)
	{
		return 0;
	}
	if (s_frontDist <= AGV_FRONT_NEAR_CM)
	{
		return 0;
	}
	if ((unsigned int)(nowMs - s_frontResultMs) > AGV_FRONT_STALE_MS)
	{
		return 0;
	}
	return 1;
}

/*
 * 函数: Agv_ServiceUltrasonic
 * 功能: 非阻塞超声波服务: 轮询结果; 空闲时每 100ms 启动一次前向测距
 * 参数: nowMs - 当前毫秒计数
 * 说明: Agv_Update 每次主循环调用都必须调用本函数, 保证测距结果及时取走;
 *       扫描/辅助状态下不启动前向测距(此时舵机不在正前方)
 */
static void Agv_ServiceUltrasonic(unsigned int nowMs)
{
	unsigned char d;

	if (s_usPurpose != AGV_US_NONE)
	{
		if (Ultrasonic_Poll(&d))
		{
			if (s_usPurpose == AGV_US_FRONT)
			{
				s_frontDist = d;
				s_frontResultMs = nowMs;
				if (d != ULTRASONIC_DIST_FAR && d <= AGV_FRONT_NEAR_CM)
				{
					if (s_frontNearCnt < 255)
					{
						s_frontNearCnt++;
					}
				}
				else
				{
					s_frontNearCnt = 0;
				}
			}
			else if (s_usPurpose == AGV_US_SCAN_LEFT)
			{
				s_distLeft = d;
				s_scanMeasured = 1;
			}
			else if (s_usPurpose == AGV_US_SCAN_RIGHT)
			{
				s_distRight = d;
				s_scanMeasured = 1;
			}
			s_usPurpose = AGV_US_NONE;
		}
		return;
	}

	if (s_state == AGV_ST_SCAN_LEFT || s_state == AGV_ST_SCAN_RIGHT ||
		s_state == AGV_ST_ASSIST_LEFT || s_state == AGV_ST_ASSIST_RIGHT ||
		s_state == AGV_ST_ASSIST_BACK)
	{
		return;                     /* 舵机不在正前方: 不做前向测距 */
	}

	if ((unsigned int)(nowMs - s_lastFrontStartMs) >= AGV_FRONT_PERIOD_MS)
	{
		s_lastFrontStartMs = nowMs;
		if (Ultrasonic_Start())
		{
			s_usPurpose = AGV_US_FRONT;
		}
		else
		{
			s_frontNearCnt = 0;     /* 模块未接/回波残留: 不让近距计数变陈旧 */
		}
	}
}

/*
 * 函数: Agv_StartAvoidTurn
 * 功能: 因单侧红外进入避障转弯, 同时统计左右交替并决定是否脱困
 * 参数: state - AGV_ST_TURN_LEFT 或 AGV_ST_TURN_RIGHT
 *       nowMs - 当前毫秒计数
 * 说明: 1.5s 内反向转弯计数达到 2 次判为振荡:
 *         最近连续 2 次前距 <=25cm -> 进入 BACK 后退拉开;
 *         否则 -> 本次直接按 600ms 脱困长转执行, 跳出左右交替。
 */
static void Agv_StartAvoidTurn(unsigned char state, unsigned int nowMs)
{
	unsigned char dir;
	unsigned char osc = 0;

	dir = (state == AGV_ST_TURN_LEFT) ? 1 : 2;

	if (s_lastTurnDir != 0)
	{
		if ((unsigned int)(nowMs - s_lastTurnMs) <= AGV_OSC_WINDOW_MS)
		{
			if (dir != s_lastTurnDir)
			{
				if (s_oscCount < 255)
				{
					s_oscCount++;
				}
			}
			else
			{
				s_oscCount = 0;
			}
		}
		else
		{
			s_oscCount = 0;
		}
	}
	s_lastTurnDir = dir;
	s_lastTurnMs = nowMs;

	if (s_oscCount >= AGV_OSC_REVERSALS)
	{
		osc = 1;
		s_oscCount = 0;
	}

	if (osc && s_frontNearCnt >= AGV_FRONT_NEAR_CONFIRM &&
		(unsigned int)(nowMs - s_frontResultMs) <= AGV_FRONT_STALE_MS)
	{
		/* V 型角: 左右交替且前方确实近 -> 后退拉开空间;
		 * 记住最后转弯方向, 后退结束后沿该方向做小角度转向离开 */
		s_lastTurnDir = 0;
		Agv_EnterState(AGV_ST_BACK, nowMs);
		s_backFromV = 1;
		s_vEscapeDir = dir;
		return;
	}

	/* 前方不近/未知: 用固定 600ms 长转直接跳出左右交替 */
	s_turnEscape = osc;
	s_turnLockMs = osc ? AGV_ESCAPE_TURN_MS : AGV_TURN_MIN_MS;
	Agv_EnterState(state, nowMs);
}

/*
 * 函数: Agv_UpdateCruise
 * 功能: 直行状态更新(红外为主, 双灯先确认再用最近前距验证)
 * 参数: nowMs - 当前毫秒计数
 */
static void Agv_UpdateCruise(unsigned int nowMs)
{
	if (s_leftStable && s_rightStable)
	{
		if (s_bothIgnoreSteps > 0)
		{
			return;                 /* 误触发冷却期内继续直行 */
		}
		if (s_bothCnt < 255)
		{
			s_bothCnt++;
		}
		if (s_bothCnt < AGV_BOTH_CONFIRM_STEPS)
		{
			return;                 /* 双灯需连续保持 150ms 才验证 */
		}
		s_bothCnt = 0;
		if (Agv_FrontFar(nowMs))
		{
			if (s_bothIgnoreCount < AGV_BOTH_IGNORE_MAX)
			{
				/* 前方明确有距离: 先判为误触发/侧面障碍, 不停车, 冷却后继续 */
				s_bothIgnoreCount++;
				s_bothIgnoreSteps = AGV_BOTH_IGNORE_STEPS;
				return;
			}
			if (s_scanDone &&
				(unsigned int)(nowMs - s_lastScanMs) < AGV_SCAN_COOLDOWN_MS)
			{
				/* 还在扫描冷却期: 再直行一个冷却窗口, 冷却结束仍双灯挡再扫 */
				s_bothIgnoreSteps = AGV_BOTH_IGNORE_STEPS;
				return;
			}
			/* 连续多次双灯亮但前距仍远: 不再一直直行, 停车舵机扫描两侧,
			 * 防低矮障碍(超声波测不到)被车头一直顶着走 */
			s_bothIgnoreCount = 0;
			s_lastScanMs = nowMs;
			s_scanDone = 1;
			Agv_EnterState(AGV_ST_SCAN_LEFT, nowMs);
			return;
		}
		Agv_EnterState(AGV_ST_BACK, nowMs);
		return;
	}

	s_bothCnt = 0;
	s_bothIgnoreCount = 0;
	if (s_rightStable)
	{
		Agv_StartAvoidTurn(AGV_ST_TURN_LEFT, nowMs);
	}
	else if (s_leftStable)
	{
		Agv_StartAvoidTurn(AGV_ST_TURN_RIGHT, nowMs);
	}
}

/*
 * 函数: Agv_UpdateTurn
 * 功能: 转弯状态更新(单侧避障转弯和脱困长转共用)
 * 参数: nowMs       - 当前毫秒计数
 *       isLeftTurn  - 1=TURN_LEFT, 0=TURN_RIGHT
 *       elapsed     - 进入当前状态后的毫秒数
 * 说明: 锁定期(s_turnLockMs)内忽略传感器变化, 防转弯扫到另一侧障碍抖动;
 *       脱困长转(s_turnEscape=1)到点固定重判
 */
static void Agv_UpdateTurn(unsigned int nowMs, unsigned char isLeftTurn,
	unsigned int elapsed)
{
	if (elapsed < s_turnLockMs)
	{
		return;
	}

	if (s_turnEscape)
	{
		if (s_leftStable && s_rightStable)
		{
			/* 振荡脱困长转后两侧仍挡: 同样按 V 角后退处理,
			 * 后退结束必须小角度转向离开, 不能直接直行开回去 */
			Agv_EnterState(AGV_ST_BACK, nowMs);
			s_backFromV = 1;
			s_vEscapeDir = isLeftTurn ? 1 : 2;
		}
		else
		{
			Agv_EnterState(AGV_ST_CRUISE, nowMs);
		}
		return;
	}

	if (s_leftStable && s_rightStable)
	{
		Agv_EnterState(AGV_ST_BACK, nowMs);
		return;
	}

	if (isLeftTurn)
	{
		if (!s_rightStable)
		{
			Agv_EnterState(AGV_ST_CRUISE, nowMs);
			return;
		}
	}
	else
	{
		if (!s_leftStable)
		{
			Agv_EnterState(AGV_ST_CRUISE, nowMs);
			return;
		}
	}

	if (elapsed >= AGV_TURN_MAX_MS)
	{
		Agv_EnterState(AGV_ST_BACK, nowMs);
	}
}

/*
 * 函数: Agv_UpdateStallBack
 * 功能: 转弯堵转后的定距后退, 退完按红外选择转向方向(绝不直接直行)
 * 参数: nowMs   - 当前毫秒计数
 *       elapsed - 进入 BACK 后的毫秒数
 * 说明: 后退目标按两轮脉冲合计计算(每轮约 AGV_STALL_BACK_PULSES 个, 约10cm),
 *       同时有 AGV_STALL_BACK_MAX_MS 超时保护; 不依赖超声波前距(低矮障碍
 *       超声波可能测不到); 退完: 一侧障碍转向另一侧, 否则延续被中断的
 *       转弯方向, 用 Agv_StartAvoidTurn 至少转 300ms 再回直行
 */
static void Agv_UpdateStallBack(unsigned int nowMs, unsigned int elapsed)
{
	unsigned int cur;
	unsigned int delta;
	unsigned int target;
	unsigned char dir;
	unsigned char state;

	cur = Encoder_GetPulseCount(ENC_LEFT) + Encoder_GetPulseCount(ENC_RIGHT);
	target = (unsigned int)AGV_STALL_BACK_PULSES * 2U;
	delta = (unsigned int)(cur - s_stallBackStart);

	if (delta < target && elapsed < AGV_STALL_BACK_MAX_MS)
	{
		return;                     /* 继续后退 */
	}
	s_backFromStall = 0;

	dir = s_stallTurnDir;
	if (s_rightStable && !s_leftStable)
	{
		dir = 1;                    /* 右侧有障碍 -> 向左转 */
	}
	else if (s_leftStable && !s_rightStable)
	{
		dir = 2;                    /* 左侧有障碍 -> 向右转 */
	}
	state = (dir == 1) ? AGV_ST_TURN_LEFT : AGV_ST_TURN_RIGHT;
	Agv_StartAvoidTurn(state, nowMs);
}

/*
 * 函数: Agv_UpdateBack
 * 功能: 后退状态更新: 前距反馈控制后退距离, 结束后重新决策
 * 参数: nowMs   - 当前毫秒计数
 *       elapsed - 进入后退状态后的毫秒数
 * 说明: 至少退 AGV_BACK_MIN_MS(450ms); 之后若前距仍 < AGV_FRONT_CLEAR_CM(35cm)
 *       且未超过 AGV_BACK_MAX_MS(1000ms)就继续退, 直到前方拉开或超时;
 *       结束后两侧仍挡时用最近前距判断: 前方已远 -> 回直行, 仍近 -> 长转脱困
 */
static void Agv_UpdateBack(unsigned int nowMs, unsigned int elapsed)
{
	unsigned char frontClear;
	unsigned char frontUnknown;
	unsigned char irClear;
	unsigned char dir;

	if (s_backFromStall)
	{
		Agv_UpdateStallBack(nowMs, elapsed);
		return;
	}

	if (elapsed < AGV_BACK_MIN_MS)
	{
		return;
	}

	irClear = (!s_leftStable && !s_rightStable);
	frontClear = 0;
	frontUnknown = (s_frontDist == ULTRASONIC_DIST_FAR) ? 1 : 0;
	if (!frontUnknown && s_frontDist >= AGV_FRONT_CLEAR_CM &&
		(unsigned int)(nowMs - s_frontResultMs) <= AGV_FRONT_STALE_MS)
	{
		frontClear = 1;
	}

	/* 还没退够最大时间, 前方没拉开 (且不是"前距未知但红外全清") -> 继续退 */
	if (elapsed < AGV_BACK_MAX_MS && !frontClear && !(frontUnknown && irClear))
	{
		return;
	}

	/* V 角振荡后退完成: 不再直行(否则会又开回 V 角), 改为小角度转向离开。
	 * 方向判断: 哪侧还有障碍就背离哪侧; 两侧状态相同(都清晰/都挡)时
	 * 延续刚才振荡中最后一次转弯的方向, 继续转离 V 角 */
	if (s_backFromV)
	{
		dir = s_vEscapeDir;
		if (s_rightStable && !s_leftStable)
		{
			dir = 1;                /* 右侧有障碍 -> 向左小转 */
		}
		else if (s_leftStable && !s_rightStable)
		{
			dir = 2;                /* 左侧有障碍 -> 向右小转 */
		}
		s_backFromV = 0;
		s_assistMs = AGV_V_TURN_MS;
		s_vTurnActive = 1;
		s_vTurnRepeats = 0;
		if (dir == 1)
		{
			Agv_EnterState(AGV_ST_ASSIST_LEFT, nowMs);
		}
		else
		{
			Agv_EnterState(AGV_ST_ASSIST_RIGHT, nowMs);
		}
		return;
	}

	if (s_rightStable && !s_leftStable)
	{
		Agv_StartAvoidTurn(AGV_ST_TURN_LEFT, nowMs);
		return;
	}
	if (s_leftStable && !s_rightStable)
	{
		Agv_StartAvoidTurn(AGV_ST_TURN_RIGHT, nowMs);
		return;
	}
	if (irClear)
	{
		Agv_EnterState(AGV_ST_CRUISE, nowMs);
		return;
	}

	/* 两侧仍都挡: 前距达到清障阈值(>=35cm)才回直行; 26~34cm 虽 >25 但不够
	 * 安全, 仍按固定方向长转脱困, 防止又向前顶回障碍 */
	if (frontClear)
	{
		Agv_EnterState(AGV_ST_CRUISE, nowMs);
		s_bothIgnoreSteps = AGV_BOTH_IGNORE_STEPS;
		return;
	}

	s_turnEscape = 1;
	s_turnLockMs = AGV_ESCAPE_TURN_MS;
	if (s_escapeDir == 0)
	{
		s_escapeDir = 1;
		Agv_EnterState(AGV_ST_TURN_LEFT, nowMs);
	}
	else
	{
		s_escapeDir = 0;
		Agv_EnterState(AGV_ST_TURN_RIGHT, nowMs);
	}
}

/*
 * 函数: Agv_Decide
 * 功能: 舵机扫描结束后按左右测距选择动作
 * 参数: nowMs - 当前毫秒计数
 * 说明: 两侧都 < AGV_SIDE_MIN_CM 才后退; 否则向距离大的一侧小角度转弯
 */
static void Agv_Decide(unsigned int nowMs)
{
	s_assistMs = AGV_ASSIST_TURN_MS;
	s_vTurnActive = 0;
	s_vTurnRepeats = 0;
	if (s_distLeft < AGV_SIDE_MIN_CM && s_distRight < AGV_SIDE_MIN_CM)
	{
		Agv_EnterState(AGV_ST_ASSIST_BACK, nowMs);
	}
	else if (s_distLeft >= s_distRight)
	{
		Agv_EnterState(AGV_ST_ASSIST_LEFT, nowMs);
	}
	else
	{
		Agv_EnterState(AGV_ST_ASSIST_RIGHT, nowMs);
	}
}

/*
 * 函数: Agv_UpdateScanLeft
 * 功能: 卡死兜底: 停车, 舵机左转稳定后启动非阻塞测距, 完成转右侧
 * 参数: nowMs   - 当前毫秒计数
 *       elapsed - 进入 SCAN_LEFT 后的毫秒数
 */
static void Agv_UpdateScanLeft(unsigned int nowMs, unsigned int elapsed)
{
	if (s_scanMeasured)
	{
		Agv_EnterState(AGV_ST_SCAN_RIGHT, nowMs);
		return;
	}
	if (elapsed < AGV_SERVO_SETTLE_MS)
	{
		return;
	}
	if (elapsed >= (AGV_SERVO_SETTLE_MS + AGV_SCAN_TIMEOUT_MS))
	{
		/* 测距模块异常/超时: 按远处理并继续流程, 绝不卡在扫描 */
		if (s_usPurpose == AGV_US_SCAN_LEFT)
		{
			Ultrasonic_Abort();
			s_usPurpose = AGV_US_NONE;
		}
		s_distLeft = ULTRASONIC_DIST_FAR;
		Agv_EnterState(AGV_ST_SCAN_RIGHT, nowMs);
		return;
	}
	if (s_scanStarted || s_usPurpose != AGV_US_NONE)
	{
		return;                     /* 等本次测距结果或前一次测距结束 */
	}
	if (Ultrasonic_Start())
	{
		s_usPurpose = AGV_US_SCAN_LEFT;
		s_scanStarted = 1;
	}
}

/*
 * 函数: Agv_UpdateScanRight
 * 功能: 卡死兜底: 舵机右转稳定后测距, 回中并按距离决策
 * 参数: nowMs   - 当前毫秒计数
 *       elapsed - 进入 SCAN_RIGHT 后的毫秒数
 */
static void Agv_UpdateScanRight(unsigned int nowMs, unsigned int elapsed)
{
	if (!s_scanMeasured)
	{
		if (elapsed < AGV_SERVO_SETTLE_MS)
		{
			return;
		}
		if (elapsed >= (AGV_SERVO_SETTLE_MS + AGV_SCAN_TIMEOUT_MS))
		{
			if (s_usPurpose == AGV_US_SCAN_RIGHT)
			{
				Ultrasonic_Abort();
				s_usPurpose = AGV_US_NONE;
			}
			s_distRight = ULTRASONIC_DIST_FAR;
			s_scanMeasured = 1;
		}
		else if (!s_scanStarted && s_usPurpose == AGV_US_NONE)
		{
			if (Ultrasonic_Start())
			{
				s_usPurpose = AGV_US_SCAN_RIGHT;
				s_scanStarted = 1;
			}
		}
		return;
	}

	Servo_SetPosition(SERVO_POS_CENTER);
	Agv_Decide(nowMs);
}

/*
 * 函数: Agv_TryStuckScan
 * 功能: 双灯持续卡住时的兜底判断: 前距有距离则忽略, 真卡死才扫舵机
 * 参数: nowMs - 当前毫秒计数
 * 返回: 1=已处理(切状态/回直行), 0=扫描冷却中暂不处理
 */
static unsigned char Agv_TryStuckScan(unsigned int nowMs)
{
	if (s_scanDone &&
		(unsigned int)(nowMs - s_lastScanMs) < AGV_SCAN_COOLDOWN_MS)
	{
		return 0;
	}

	if (Agv_FrontFar(nowMs))
	{
		Agv_EnterState(AGV_ST_CRUISE, nowMs);
		s_bothIgnoreSteps = AGV_BOTH_IGNORE_STEPS;
		return 1;
	}

	s_lastScanMs = nowMs;
	s_scanDone = 1;
	Agv_EnterState(AGV_ST_SCAN_LEFT, nowMs);
	return 1;
}

/*
 * 函数: Agv_Init
 * 功能: 初始化避障传感器、舵机、超声波与状态机(电机保持停止)
 */
void Agv_Init(void)
{
	Obstacle_Init();
	Servo_Init();
	Ultrasonic_Init();

	s_state = AGV_ST_IDLE;
	s_stateMs = 0;
	s_lastStepMs = 0;
	s_dutyLeft = 0;
	s_dutyRight = 0;
	s_leftStable = 0;
	s_rightStable = 0;
	s_leftCnt = 0;
	s_rightCnt = 0;
	s_turnLockMs = AGV_TURN_MIN_MS;
	s_turnEscape = 0;
	s_escapeDir = 0;
	s_bothCnt = 0;
	s_bothIgnoreSteps = 0;
	s_bothIgnoreCount = 0;
	s_stuckSteps = 0;
	s_lastScanMs = 0;
	s_scanDone = 0;
	s_scanMeasured = 0;
	s_scanStarted = 0;
	s_distLeft = ULTRASONIC_DIST_FAR;
	s_distRight = ULTRASONIC_DIST_FAR;
	s_usPurpose = AGV_US_NONE;
	s_lastFrontStartMs = 0;
	s_frontDist = ULTRASONIC_DIST_FAR;
	s_frontResultMs = 0;
	s_frontNearCnt = 0;
	s_lastTurnDir = 0;
	s_lastTurnMs = 0;
	s_oscCount = 0;
	s_backFromV = 0;
	s_vEscapeDir = 0;
	s_assistMs = AGV_ASSIST_TURN_MS;
	s_vTurnActive = 0;
	s_vTurnRepeats = 0;
	s_encLastTotal = 0;
	s_encoderSeen = 0;
	s_stallLastCount = 0;
	s_stallLastChangeMs = 0;
	s_backFromStall = 0;
	s_stallTurnDir = 0;
	s_stallBackStart = 0;
}

/*
 * 函数: Agv_Start
 * 功能: 进入自巡航模式: 舵机回中, 采样红外, 立即开始前向测距并直行
 * 说明: 若启动时两灯都亮, 预置双灯确认计数, 下一步用前距验证
 */
void Agv_Start(void)
{
	unsigned int now;

	now = Tick_GetMs();
	Ultrasonic_Abort();

	s_lastStepMs = now;
	Servo_SetPosition(SERVO_POS_CENTER);

	s_leftStable = Obstacle_IsLeftBlocked();
	s_rightStable = Obstacle_IsRightBlocked();
	s_leftCnt = 0;
	s_rightCnt = 0;
	s_turnLockMs = AGV_TURN_MIN_MS;
	s_turnEscape = 0;
	s_escapeDir = 0;
	s_bothCnt = 0;
	s_bothIgnoreSteps = 0;
	s_bothIgnoreCount = 0;
	s_stuckSteps = 0;
	s_lastScanMs = 0;
	s_scanDone = 0;
	s_scanMeasured = 0;
	s_scanStarted = 0;
	s_distLeft = ULTRASONIC_DIST_FAR;
	s_distRight = ULTRASONIC_DIST_FAR;
	s_usPurpose = AGV_US_NONE;
	s_lastFrontStartMs = (unsigned int)(now - AGV_FRONT_PERIOD_MS);
	s_frontDist = ULTRASONIC_DIST_FAR;
	s_frontResultMs = now;
	s_frontNearCnt = 0;
	s_lastTurnDir = 0;
	s_lastTurnMs = 0;
	s_oscCount = 0;
	s_backFromV = 0;
	s_vEscapeDir = 0;
	s_assistMs = AGV_ASSIST_TURN_MS;
	s_vTurnActive = 0;
	s_vTurnRepeats = 0;
	s_backFromStall = 0;
	s_stallTurnDir = 0;
	s_stallBackStart = 0;
	s_stallLastChangeMs = now;
	s_encLastTotal = Encoder_GetPulseCount(ENC_LEFT) +
		Encoder_GetPulseCount(ENC_RIGHT);
	s_stallLastCount = s_encLastTotal;
	s_encoderSeen = (s_encLastTotal != 0) ? 1 : 0;

	Agv_EnterState(AGV_ST_CRUISE, now);
	if (s_leftStable && s_rightStable)
	{
		s_bothCnt = AGV_BOTH_CONFIRM_STEPS;
	}
}

/*
 * 函数: Agv_Stop
 * 功能: 退出自巡航模式: 取消测距、停车、舵机回中并复位状态
 */
void Agv_Stop(void)
{
	Ultrasonic_Abort();
	s_usPurpose = AGV_US_NONE;
	s_state = AGV_ST_IDLE;
	Agv_ApplyStop();
	Servo_SetPosition(SERVO_POS_CENTER);
	s_turnEscape = 0;
	s_bothCnt = 0;
	s_bothIgnoreSteps = 0;
	s_bothIgnoreCount = 0;
	s_stuckSteps = 0;
	s_scanMeasured = 0;
	s_scanStarted = 0;
	s_frontNearCnt = 0;
	s_lastTurnDir = 0;
	s_oscCount = 0;
	s_backFromV = 0;
	s_backFromStall = 0;
	s_vTurnActive = 0;
	s_vTurnRepeats = 0;
}

/*
 * 函数: Agv_Update
 * 功能: 自巡航避障状态机周期更新 + 非阻塞超声波服务
 * 说明: 主循环每次循环调用; 超声波服务每次调用都执行,
 *       状态机每 AGV_STEP_MS(10ms) 执行一步
 */
void Agv_Update(unsigned int nowMs)
{
	unsigned int elapsed;
	unsigned int curPulse;
	unsigned int stallTimeout;

	if (s_state == AGV_ST_IDLE)
	{
		return;
	}

	/* 每次主循环都轮询/按周期启动测距, 不等待回波 */
	Agv_ServiceUltrasonic(nowMs);

	if ((unsigned int)(nowMs - s_lastStepMs) < AGV_STEP_MS)
	{
		return;
	}
	s_lastStepMs = nowMs;

	if (s_bothIgnoreSteps > 0)
	{
		s_bothIgnoreSteps--;
	}

	Agv_SampleSensors();
	elapsed = (unsigned int)(nowMs - s_stateMs);

	/* 码盘脉冲监测: 记录是否见过脉冲(测速已接)并做转弯堵转判断 */
	curPulse = Encoder_GetPulseCount(ENC_LEFT) +
		Encoder_GetPulseCount(ENC_RIGHT);
	if (curPulse != s_encLastTotal)
	{
		s_encLastTotal = curPulse;
		s_encoderSeen = 1;
	}

	if (s_state == AGV_ST_TURN_LEFT || s_state == AGV_ST_TURN_RIGHT ||
		s_state == AGV_ST_ASSIST_LEFT || s_state == AGV_ST_ASSIST_RIGHT)
	{
		if (s_state == AGV_ST_ASSIST_LEFT || s_state == AGV_ST_ASSIST_RIGHT)
		{
			/* 辅助转(含 350ms V 角小转)用更短阈值, 否则还没判堵转就已到点 */
			stallTimeout = AGV_STALL_ASSIST_TIMEOUT_MS;
		}
		else
		{
			stallTimeout = AGV_STALL_TIMEOUT_MS;
		}
		if (curPulse != s_stallLastCount)
		{
			s_stallLastCount = curPulse;
			s_stallLastChangeMs = nowMs;
		}
		else if (AGV_STALL_DETECT_ENABLE && s_encoderSeen &&
			(unsigned int)(nowMs - s_stallLastChangeMs) >= stallTimeout)
		{
			/* 转弯中轮子长时间不转: 判堵转, 退出转弯, 定距后退再转 */
			if (s_state == AGV_ST_TURN_LEFT || s_state == AGV_ST_ASSIST_LEFT)
			{
				s_stallTurnDir = 1;
			}
			else
			{
				s_stallTurnDir = 2;
			}
			Agv_EnterState(AGV_ST_BACK, nowMs);
			s_backFromStall = 1;
			s_stallBackStart = curPulse;
			return;
		}
	}

	/* 卡死兜底计时: 仅普通避障状态、双灯稳定、且不在误判冷却期才累计 */
	if (s_state == AGV_ST_CRUISE ||
		s_state == AGV_ST_TURN_LEFT ||
		s_state == AGV_ST_TURN_RIGHT ||
		s_state == AGV_ST_BACK)
	{
		if (s_leftStable && s_rightStable && s_bothIgnoreSteps == 0)
		{
			if (s_stuckSteps < 255)
			{
				s_stuckSteps++;
			}
			if (s_stuckSteps >= AGV_STUCK_STEPS)
			{
				s_stuckSteps = 0;
				if (Agv_TryStuckScan(nowMs))
				{
					return;
				}
			}
		}
		else
		{
			s_stuckSteps = 0;
		}
	}
	else
	{
		s_stuckSteps = 0;
	}

	switch (s_state)
	{
	case AGV_ST_CRUISE:
		Agv_UpdateCruise(nowMs);
		break;

	case AGV_ST_TURN_LEFT:
		Agv_UpdateTurn(nowMs, 1, elapsed);
		break;

	case AGV_ST_TURN_RIGHT:
		Agv_UpdateTurn(nowMs, 0, elapsed);
		break;

	case AGV_ST_BACK:
		Agv_UpdateBack(nowMs, elapsed);
		break;

	case AGV_ST_SCAN_LEFT:
		Agv_UpdateScanLeft(nowMs, elapsed);
		break;

	case AGV_ST_SCAN_RIGHT:
		Agv_UpdateScanRight(nowMs, elapsed);
		break;

	case AGV_ST_ASSIST_LEFT:
	case AGV_ST_ASSIST_RIGHT:
		if (elapsed >= s_assistMs)
		{
			/* V 角脱困小转后若两侧仍都挡, 沿同方向再小转一段(最多2次),
			 * 避免转一点就直行又撞回墙角; 否则回直行交给红外 */
			if (s_vTurnActive && s_leftStable && s_rightStable &&
				s_vTurnRepeats < AGV_V_TURN_MAX_REPEAT)
			{
				s_vTurnRepeats++;
				Agv_EnterState(s_state, nowMs);
			}
			else
			{
				s_vTurnActive = 0;
				s_vTurnRepeats = 0;
				Agv_EnterState(AGV_ST_CRUISE, nowMs);
			}
		}
		break;

	case AGV_ST_ASSIST_BACK:
		if (elapsed >= AGV_ASSIST_BACK_MS)
		{
			Agv_EnterState(AGV_ST_CRUISE, nowMs);
		}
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
 * 功能: 返回当前状态机状态编号(0~9), 供 LCD 调试显示
 */
unsigned char Agv_GetState(void)
{
	return s_state;
}
