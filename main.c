/*
 * main.c - 蓝牙遥控/自巡航小车(6 字节定长帧 + 模式切换 + 开环速度补偿 + LCD 调试显示)
 * 蓝牙模块接线: 模块 VCC->VCC, GND->GND, TXD->P3.0, RXD->P3.1
 *
 * 数据包(手机 App 配置: 包头 1 字节 + 3 个数据字节 + 校验 1 字节 + 包尾 1 字节):
 *   A5 | MODE | CMD | SPEED | 校验 | 5A
 *   MODE  : 0=蓝牙控制(默认) 1=自巡航 2=循迹(两路红外跟黑线)
 *   CMD   : 0=停止 1=前进 2=后退 3=左转 4=右转
 *   SPEED : 0=保持 1=加速一档 2=减速一档
 *   校验  : App 自动计算(累加和/异或均可, 固件都接受)
 *   按下移动键发对应 CMD, 松开发 00
 *   调速键按下时 SPEED 发 1/2, 松开以及平时必须发 0
 *   自巡航模式下 CMD/SPEED 被忽略, 由 App/agv.c 自主直行避障;
 *   循迹模式下 CMD/SPEED 被忽略, 由 App/track.c 按黑线自动行驶;
 *   切换模式时会先停车再切换, 上电默认蓝牙控制模式
 *
 * 控制方式(见 board_config.h 的 CAR_USE_PID):
 *   - CAR_USE_PID=0 开环控制(当前默认): 速度档位直接作为 PWM 占空比,
 *     左右轮各自用 OPENLOOP_TRIM_* 补偿百分点修正偏慢的一侧
 *   - CAR_USE_PID=1 速度闭环 PID: 每 100ms 采样左右轮速度(脉冲/秒),
 *     PID 计算两路 PWM 占空比, 保证实际速度跟随设定档位
 *   - 测速码盘(20 格): 左轮 D0->P3.2(INT0)/右轮 D0->P3.3(INT1);
 *     循迹传感器已改接 P3.6(左)/P3.7(右), 与码盘互不干扰, 无需换线
 *   - 调速档位 50%~100%: 开环时是占空比档位, 闭环时是目标速度档位
 *   - 左/右转: 内侧轮刹车, 外侧轮按 min(档位, MOTOR_TURN_PERCENT) 前进
 *
 * LCD 调试显示(板上 J6 接口, RS=P1.0 RW=P1.1 E=P2.5 数据=P0):
 *   第一行: L:xxx R:xxx RPM   左/右轮实测转速(转/分)
 *   第二行(蓝牙): T:xxx D:xxx/xxx   目标转速 + 左/右 PWM 占空比(%)
 *   第二行(自巡航): AUTO S:x D:xx/xx 状态机状态 + 左/右 PWM 占空比(%)
 *   第二行(循迹): LINE S:x D:xx/xx 循迹状态(0 停 1 直 2 左 3 右) + 占空比(%)
 *   注意: P1.0/P1.1 同时是流水灯 L0/L1, 开启 LCD 后 L1/L2 状态灯不再驱动
 *
 * 注意:
 *   1. 蓝牙控制时不要插 USB(CH340 与蓝牙模块都占用 P3.0/P3.1)
 *   2. 烧录前先拔掉蓝牙模块的 TXD 线
 *   3. 第一次测试先把小车架空
 */

#include "board_config.h"
#include "motor.h"
#include "bt.h"
#include "tick.h"
#include "encoder.h"
#include "lcd1602.h"
#include "agv.h"
#include "track.h"
#if (CAR_USE_PID)
#include "pid.h"
#endif

/* 通信超时(毫秒):
 *   手机 App 按住按键期间会定时重复发送同一命令(心跳), 所以超时可以设得比较短。
 *   超过这个时间没有合法数据包 -> 刹车, 防止松开包丢失/蓝牙断连后小车一直跑。
 *   取值应略大于 App 的发送间隔(例如 App 每 100ms 发一次, 这里用 250 很安全);
 *   如果按住时出现"走走停停", 说明这个值小于 App 的发送间隔, 适当调大。
 *   改成 0 可以关闭自动刹车。
 */
#define RX_TIMEOUT_MS   250

/* ---------- 速度调节参数 ---------- */
#define SPEED_DEFAULT   80      /* 上电默认速度档位(%), 降低一部分留余量/防电压跌落 */
#define SPEED_MIN       50      /* 最低速度档位(%) */
#define SPEED_MAX       100     /* 最高速度档位(%) */
#define SPEED_STEP      10      /* 每按一次调速键变化量(%) */

/* ---------- 速度闭环参数 ---------- */
#define PID_PERIOD_MS   100     /* PID 控制周期(ms) */
#define SPEED_MAX_PPS   50      /* 100% 档对应的目标速度(脉冲/秒)
                                 * 厂家结论 1 个脉冲约走 1cm, 即约 50cm/s;
                                 * 如果满档明显达不到或太慢, 可微调这个值 */

/* ---------- LCD 调试显示 ---------- */
#define LCD_REFRESH_MS  250     /* LCD 刷新周期(ms) */

/* 开启 LCD 时 P1.0/P1.1 被 LCD 的 RS/RW 占用, 状态灯宏变为空操作;
 * 关闭 LCD 后恢复用流水灯 L1/L2 指示前进/左转状态 */
#if (LCD_DEBUG_ENABLE)
	#define STATUS_L1(v)
	#define STATUS_L2(v)
#else
	#define STATUS_L1(v)    (LED_L1 = (v))
	#define STATUS_L2(v)    (LED_L2 = (v))
#endif

static unsigned char s_mode = BT_MODE_BT;           /* 运行模式 0=蓝牙 1=自巡航 2=循迹 */
static unsigned char s_cmd = 0;                     /* 当前命令 0~4(仅蓝牙模式使用) */
static unsigned char s_runSpeed = SPEED_DEFAULT;    /* 当前速度档位 50~100 */
static unsigned char s_lastSpd = BT_SPEED_NONE;     /* 上一包的调速字节(边沿检测) */
static unsigned int  s_lastPacketMs = 0;            /* 上一帧合法数据包的时间 */
static unsigned int  s_lastLcdMs = 0;               /* 上一次 LCD 刷新的时间 */
static unsigned char s_dutyLeft = 0;                /* 逻辑左电机 PWM 占空比(仅显示用) */
static unsigned char s_dutyRight = 0;               /* 逻辑右电机 PWM 占空比(仅显示用) */
#if (CAR_USE_PID)
static unsigned int  s_lastPidMs = 0;               /* 上一次 PID 计算的时间 */
static PID_State s_pidLeft;                         /* 左轮 PID 状态 */
static PID_State s_pidRight;                        /* 右轮 PID 状态 */
#endif

/*
 * 函数: Car_PercentToPps
 * 功能: 把速度档位百分比换算成目标脉冲频率(脉冲/秒)
 */
static unsigned int Car_PercentToPps(unsigned char percent)
{
	return (unsigned int)percent * SPEED_MAX_PPS / 100;
}

/*
 * 函数: Car_TurnPercent
 * 功能: 取转向时外侧轮的目标速度档位
 * 说明: 转向速度不超过 MOTOR_TURN_PERCENT, 避免转向太快变成原地打转
 */
static unsigned char Car_TurnPercent(void)
{
	unsigned char percent = s_runSpeed;

	if (percent > MOTOR_TURN_PERCENT)
	{
		percent = MOTOR_TURN_PERCENT;
	}
	return percent;
}

#if (CAR_USE_PID == 0)
/*
 * 函数: Car_Trim
 * 功能: 开环模式下给速度档位叠加左右补偿, 并限幅到 0~100
 * 参数: percent - 速度档位(占空比百分比)
 *       trim    - 补偿百分点(正数加快, 负数减慢)
 */
static unsigned char Car_Trim(unsigned char percent, int trim)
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
#endif

/*
 * 函数: Car_Execute
 * 功能: 按命令码执行动作, 更新状态灯; 开环时下发带补偿的占空比, 闭环时复位 PID
 * 说明: 只在命令变化或速度变化时调用, 避免重复初始化
 *       注意当前接线/配置下: 逻辑 LEFT 通道驱动实车右轮, 逻辑 RIGHT 通道驱动实车左轮;
 *       为和 LCD/用户看到的实车左右一致, 这里按"实车左/右"算占空比再交叉赋给逻辑通道
 */
static void Car_Execute(unsigned char cmd)
{
	unsigned char turnPercent;
	unsigned char physLeftDuty;
	unsigned char physRightDuty;

	physLeftDuty = s_runSpeed;
	physRightDuty = s_runSpeed;

#if (CAR_USE_PID == 0)
	/* 开环: 按实车左右叠加补偿 */
	if (cmd == BT_CMD_FORWARD)
	{
		physLeftDuty  = Car_Trim(s_runSpeed, OPENLOOP_TRIM_L_FWD);
		physRightDuty = Car_Trim(s_runSpeed, OPENLOOP_TRIM_R_FWD);
	}
	else if (cmd == BT_CMD_BACKWARD)
	{
		physLeftDuty  = Car_Trim(s_runSpeed, OPENLOOP_TRIM_L_BWD);
		physRightDuty = Car_Trim(s_runSpeed, OPENLOOP_TRIM_R_BWD);
	}
#endif

	/* 逻辑 LEFT = 实车右轮, 逻辑 RIGHT = 实车左轮 */
	Motor_SetSpeed(MOTOR_LEFT, physRightDuty);
	Motor_SetSpeed(MOTOR_RIGHT, physLeftDuty);
	s_dutyLeft = physRightDuty;     /* 逻辑左(实车右)占空比, 供 LCD 显示 */
	s_dutyRight = physLeftDuty;     /* 逻辑右(实车左)占空比, 供 LCD 显示 */
#if (CAR_USE_PID)
	s_lastPidMs = Tick_GetMs();
#endif

	switch (cmd)
	{
	case BT_CMD_FORWARD:                /* 前进 */
		STATUS_L1(0);
		STATUS_L2(1);
#if (CAR_USE_PID)
		PID_Reset(&s_pidLeft, s_runSpeed);
		PID_Reset(&s_pidRight, s_runSpeed);
#endif
		Motor_Forward();
		break;

	case BT_CMD_BACKWARD:               /* 后退 */
		STATUS_L1(1);
		STATUS_L2(1);
#if (CAR_USE_PID)
		PID_Reset(&s_pidLeft, s_runSpeed);
		PID_Reset(&s_pidRight, s_runSpeed);
#endif
		Motor_Backward();
		break;

	case BT_CMD_LEFT:                   /* 左转(按住持续) */
		STATUS_L2(0);
		turnPercent = Car_TurnPercent();
		s_dutyLeft = turnPercent;
		s_dutyRight = turnPercent;
#if (CAR_USE_PID)
		PID_Reset(&s_pidLeft, turnPercent);
		PID_Reset(&s_pidRight, turnPercent);
#endif
		Motor_TurnLeft();
		break;

	case BT_CMD_RIGHT:                  /* 右转(按住持续) */
		STATUS_L2(1);
		turnPercent = Car_TurnPercent();
		s_dutyLeft = turnPercent;
		s_dutyRight = turnPercent;
#if (CAR_USE_PID)
		PID_Reset(&s_pidLeft, turnPercent);
		PID_Reset(&s_pidRight, turnPercent);
#endif
		Motor_TurnRight();
		break;

	default:                            /* 停止 */
		STATUS_L1(1);
		STATUS_L2(1);
		s_dutyLeft = 0;
		s_dutyRight = 0;
#if (CAR_USE_PID)
		PID_Reset(&s_pidLeft, 0);
		PID_Reset(&s_pidRight, 0);
#endif
		Motor_Stop();
		break;
	}
}

/*
 * 函数: Car_SetMode
 * 功能: 切换运行模式(0=蓝牙控制 1=自巡航 2=循迹)
 * 说明: 切换时先停住当前动作并清空命令/调速状态, 防止切回蓝牙模式后
 *       沿用旧命令突然开动;
 *       离开自巡航调用 Agv_Stop 停避障; 离开循迹调用 Track_Stop 停车;
 *       进入自巡航/循迹分别启动 Agv_Start / Track_Start
 */
static void Car_SetMode(unsigned char mode)
{
	if (mode == s_mode)
	{
		return;
	}

	if (s_mode == BT_MODE_AUTO)
	{
		Agv_Stop();
	}
	else if (s_mode == BT_MODE_LINE)
	{
		Track_Stop();               /* 停车退出循迹 */
	}
	else
	{
		Motor_Stop();
	}

	s_cmd = BT_CMD_STOP;
	s_lastSpd = BT_SPEED_NONE;
	s_dutyLeft = 0;
	s_dutyRight = 0;
#if (CAR_USE_PID)
	PID_Reset(&s_pidLeft, 0);
	PID_Reset(&s_pidRight, 0);
#endif
	STATUS_L1(1);
	STATUS_L2(1);

	s_mode = mode;

	if (mode == BT_MODE_AUTO)
	{
		Agv_Start();                /* 启动自巡航: 直行 + 红外避障 */
	}
	else if (mode == BT_MODE_LINE)
	{
		Track_Start();              /* 启动循迹: 两路红外跟黑线 */
	}
	/* BT_MODE_BT: 等 App 发运动命令 */
}

/*
 * 函数: Car_AdjustSpeed
 * 功能: 处理调速字节, 调整速度档位
 * 说明: 采用边沿触发, 只有调速字节发生变化时才动作一次:
 *         App 按住调速键期间会定时重复发包, 不会让速度持续飞涨;
 *         松开时 SPEED 回到 0, 下次按下(0->1/2)再次触发。
 *       速度调整后立即重新执行当前动作, 让新目标速度马上生效。
 */
static void Car_AdjustSpeed(unsigned char spd)
{
	unsigned char changed = 0;

	if (spd == s_lastSpd)
	{
		return;
	}
	s_lastSpd = spd;

	if (spd == BT_SPEED_UP)
	{
		if (s_runSpeed + SPEED_STEP <= SPEED_MAX)
		{
			s_runSpeed += SPEED_STEP;
		}
		else
		{
			s_runSpeed = SPEED_MAX;
		}
		changed = 1;
	}
	else if (spd == BT_SPEED_DOWN)
	{
		if (s_runSpeed >= SPEED_MIN + SPEED_STEP)
		{
			s_runSpeed -= SPEED_STEP;
		}
		else
		{
			s_runSpeed = SPEED_MIN;
		}
		changed = 1;
	}

	if (changed && s_cmd != BT_CMD_STOP)
	{
		Car_Execute(s_cmd);             /* 新速度目标立即生效 */
	}
}

#if (CAR_USE_PID)
/*
 * 函数: Car_PidStep
 * 功能: 执行一次速度闭环: 采样编码器速度, PID 计算并更新 PWM 占空比
 * 说明: 前进/后退两轮都闭环; 转向只闭环外侧轮, 内侧轮保持刹车占空比
 */
static void Car_PidStep(unsigned int nowMs)
{
	unsigned int leftPps;
	unsigned int rightPps;
	unsigned int targetPps;
	unsigned char turnPercent;
	unsigned char duty;

	leftPps  = Encoder_GetSpeedPps(ENC_LEFT, nowMs);
	rightPps = Encoder_GetSpeedPps(ENC_RIGHT, nowMs);

	switch (s_cmd)
	{
	case BT_CMD_FORWARD:
	case BT_CMD_BACKWARD:
		targetPps = Car_PercentToPps(s_runSpeed);

		duty = PID_Update(&s_pidLeft, (int)targetPps, (int)leftPps, s_runSpeed);
		s_dutyLeft = duty;
		Motor_SetSpeed(MOTOR_LEFT, duty);

		duty = PID_Update(&s_pidRight, (int)targetPps, (int)rightPps, s_runSpeed);
		s_dutyRight = duty;
		Motor_SetSpeed(MOTOR_RIGHT, duty);
		break;

	case BT_CMD_LEFT:                   /* 左转: 左轮刹住, 右轮闭环 */
		turnPercent = Car_TurnPercent();
		targetPps = Car_PercentToPps(turnPercent);
		s_dutyLeft = turnPercent;       /* 内侧轮刹车占空比固定 */
		duty = PID_Update(&s_pidRight, (int)targetPps, (int)rightPps, turnPercent);
		s_dutyRight = duty;
		Motor_SetSpeed(MOTOR_RIGHT, duty);
		break;

	case BT_CMD_RIGHT:                  /* 右转: 右轮刹住, 左轮闭环 */
		turnPercent = Car_TurnPercent();
		targetPps = Car_PercentToPps(turnPercent);
		s_dutyRight = turnPercent;
		duty = PID_Update(&s_pidLeft, (int)targetPps, (int)leftPps, turnPercent);
		s_dutyLeft = duty;
		Motor_SetSpeed(MOTOR_LEFT, duty);
		break;

	default:
		break;
	}
}
#endif

/*
 * 函数: Car_LcdShow3
 * 功能: 在 LCD 当前光标位置显示 3 位十进制数(超过 999 按 999 显示)
 * 说明: 直接写字符到 LCD, 不用字符串缓冲区, 节省 51 的 RAM
 */
static void Car_LcdShow3(unsigned int value)
{
	if (value > 999U)
	{
		value = 999U;
	}
	LCD_ShowChar((unsigned char)('0' + (value / 100U) % 10U));
	LCD_ShowChar((unsigned char)('0' + (value / 10U) % 10U));
	LCD_ShowChar((unsigned char)('0' + (value % 10U)));
}

/*
 * 函数: Car_LcdShow2
 * 功能: 在当前光标位置显示 2 位十进制数(超过 99 按 99 显示)
 * 说明: 自巡航第二行只有 16 列, 占空比最多 2 位够用
 */
static void Car_LcdShow2(unsigned int value)
{
	if (value > 99U)
	{
		value = 99U;
	}
	LCD_ShowChar((unsigned char)('0' + (value / 10U) % 10U));
	LCD_ShowChar((unsigned char)('0' + (value % 10U)));
}

/*
 * 函数: Car_UpdateLcd
 * 功能: 刷新 LCD 调试显示
 * 显示格式(单位 RPM, 20 脉冲/转 -> RPM = 脉冲/秒 * 3):
 *   第一行: "L:xxx R:xxx RPM "  左/右轮实测转速
 *   第二行: "T:xxx D:xxx/xxx "  目标转速 / 左右 PWM 占空比(%)
 */
static void Car_UpdateLcd(unsigned int nowMs)
{
	unsigned int leftRpm;
	unsigned int rightRpm;
	unsigned int targetRpm;
	unsigned int pps;
	unsigned char percent;

	/* 实测转速(按实车左右显示):
	 * 当前电机/测速接线对应关系下, 逻辑 ENC_LEFT 实际是实车右轮、
	 * 逻辑 ENC_RIGHT 是实车左轮, 所以这里对调后显示:
	 * 屏幕 L = 实车左轮(逻辑 RIGHT), 屏幕 R = 实车右轮(逻辑 LEFT)
	 */
	pps = Encoder_GetSpeedPps(ENC_RIGHT, nowMs);
	leftRpm = pps * 3U;
	pps = Encoder_GetSpeedPps(ENC_LEFT, nowMs);
	rightRpm = pps * 3U;

	/* 目标转速(随当前动作和速度档位变化) */
	targetRpm = 0;
	if (s_cmd != BT_CMD_STOP)
	{
		if (s_cmd == BT_CMD_FORWARD || s_cmd == BT_CMD_BACKWARD)
		{
			percent = s_runSpeed;
		}
		else
		{
			percent = Car_TurnPercent();
		}
		pps = Car_PercentToPps(percent);
		targetRpm = pps * 3U;
	}

	/* 第一行: 左/右实测转速 */
	LCD_SetCursor(0, 0);
	LCD_ShowChar('L');
	LCD_ShowChar(':');
	Car_LcdShow3(leftRpm);
	LCD_ShowChar(' ');
	LCD_ShowChar('R');
	LCD_ShowChar(':');
	Car_LcdShow3(rightRpm);
	LCD_ShowChar(' ');
	LCD_ShowChar('R');
	LCD_ShowChar('P');
	LCD_ShowChar('M');
	LCD_ShowChar(' ');

	/* 第二行:
	 * 蓝牙模式: 目标转速 + 左右占空比(同样按实车左/右显示)
	 * 自巡航模式: AUTO 状态机状态 + 当前左右占空比 */
	LCD_SetCursor(0, 1);
	if (s_mode == BT_MODE_AUTO)
	{
		LCD_ShowChar('A');
		LCD_ShowChar('U');
		LCD_ShowChar('T');
		LCD_ShowChar('O');
		LCD_ShowChar(' ');
		LCD_ShowChar('S');
		LCD_ShowChar(':');
		Car_LcdShow2((unsigned int)Agv_GetState());
		LCD_ShowChar(' ');
		LCD_ShowChar('D');
		LCD_ShowChar(':');
		Car_LcdShow2((unsigned int)Agv_GetDutyLeft());
		LCD_ShowChar('/');
		Car_LcdShow2((unsigned int)Agv_GetDutyRight());
	}
	else if (s_mode == BT_MODE_LINE)
	{
		/* "LINE S:x D:xx/xx" 恰好 16 字符 */
		LCD_ShowChar('L');
		LCD_ShowChar('I');
		LCD_ShowChar('N');
		LCD_ShowChar('E');
		LCD_ShowChar(' ');
		LCD_ShowChar('S');
		LCD_ShowChar(':');
		LCD_ShowChar((unsigned char)('0' + Track_GetState()));
		LCD_ShowChar(' ');
		LCD_ShowChar('D');
		LCD_ShowChar(':');
		Car_LcdShow2((unsigned int)Track_GetDutyLeft());
		LCD_ShowChar('/');
		Car_LcdShow2((unsigned int)Track_GetDutyRight());
	}
	else
	{
		LCD_ShowChar('T');
		LCD_ShowChar(':');
		Car_LcdShow3(targetRpm);
		LCD_ShowChar(' ');
		LCD_ShowChar('D');
		LCD_ShowChar(':');
		Car_LcdShow3((unsigned int)s_dutyRight);
		LCD_ShowChar('/');
		Car_LcdShow3((unsigned int)s_dutyLeft);
		LCD_ShowChar(' ');
	}
}

void main(void)
{
	unsigned char mode;
	unsigned char cmd;
	unsigned char spd;
	unsigned int now;

	/* 上电先关灯(流水灯低电平点亮; 开 LCD 时这两个脚归 LCD 用) */
	STATUS_L1(1);
	STATUS_L2(1);

	Motor_Init();               /* 电机停转, 启动 PWM */
	Tick_Init();                /* Timer2 1ms 时基 */
	Encoder_Init();             /* 测速外部中断(P3.2/P3.3) */
	Agv_Init();                 /* 避障红外/自巡航状态机初始化(电机保持停止) */
	Track_Init();               /* 循迹传感器引脚初始化(不启动电机) */
#if (CAR_USE_PID)
	PID_Reset(&s_pidLeft, 0);
	PID_Reset(&s_pidRight, 0);
#endif
#if (LCD_DEBUG_ENABLE)
	LCD_Init();                 /* LCD1602 调试显示(没接也不会卡死) */
#endif
	BT_Init();                  /* 9600 波特率, 开接收中断 */

	s_lastLcdMs = Tick_GetMs();

	while (1)
	{
		now = Tick_GetMs();

		if (BT_Poll(&mode, &cmd, &spd))
		{
			s_lastPacketMs = now;

			if (mode != s_mode)
			{
				Car_SetMode(mode);      /* 模式变化: 先停车再切换 */
			}

			if (s_mode == BT_MODE_BT)
			{
				if (spd == BT_SPEED_NONE)
				{
					Car_AdjustSpeed(spd);   /* 普通包: 复位调速边沿状态 */

					if (cmd != s_cmd)   /* 命令变化才执行, 重复包只刷新超时 */
					{
						s_cmd = cmd;
						Car_Execute(s_cmd);
					}
				}
				else
				{
					/* 调速包(SPEED=1/2): 只调速, 不改变运动命令。
					 * App 的调速按键包里 CMD 可能是 0, 若照常执行会把车停掉,
					 * 所以这里忽略该包的 CMD, 保持当前动作。
					 */
					Car_AdjustSpeed(spd);
				}
			}
			/* 自巡航/循迹模式: 忽略该包的 CMD/SPEED */
		}
#if (RX_TIMEOUT_MS > 0)
		else if (s_mode == BT_MODE_BT && s_cmd != 0)
		{
			if ((unsigned int)(now - s_lastPacketMs) > RX_TIMEOUT_MS)
			{
				s_cmd = 0;
				s_lastSpd = BT_SPEED_NONE;  /* 重新连接后按下调速键仍能触发 */
#if (CAR_USE_PID)
				PID_Reset(&s_pidLeft, 0);
				PID_Reset(&s_pidRight, 0);
#endif
				s_dutyLeft = 0;
				s_dutyRight = 0;
				STATUS_L1(1);
				STATUS_L2(1);
				Motor_Brake();      /* 超时急停 */
			}
		}
#endif

		/* 自巡航模式: 每次循环更新避障状态机(内部 10ms 步进, 非阻塞) */
		if (s_mode == BT_MODE_AUTO)
		{
			now = Tick_GetMs();
			Agv_Update(now);
		}
		else if (s_mode == BT_MODE_LINE)
		{
			/* 循迹模式: 每次循环更新循迹状态机(内部 10ms 步进, 非阻塞) */
			now = Tick_GetMs();
			Track_Update(now);
		}

#if (CAR_USE_PID)
		/* 速度闭环: 运动期间每 PID_PERIOD_MS 更新一次占空比
		 * 注意: 这里重新读一次时间, 因为上面 Car_Execute 刚把 s_lastPidMs
		 *       设为更新的时间; 若用循环开头较早的 now 会下溢导致立即误触发
		 */
		if (s_mode == BT_MODE_BT && s_cmd != BT_CMD_STOP)
		{
			now = Tick_GetMs();
			if ((unsigned int)(now - s_lastPidMs) >= PID_PERIOD_MS)
			{
				s_lastPidMs = now;
				Car_PidStep(now);
			}
		}
#endif

#if (LCD_DEBUG_ENABLE)
		/* LCD 调试显示: 定期刷新左右轮转速 / 目标 / 占空比 */
		now = Tick_GetMs();
		if ((unsigned int)(now - s_lastLcdMs) >= LCD_REFRESH_MS)
		{
			s_lastLcdMs = now;
			Car_UpdateLcd(now);
		}
#endif
	}
}
