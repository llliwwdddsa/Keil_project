/*
 * main.c - 蓝牙遥控小车(5 字节定长帧 + 按住/松开控制 + 速度调节)
 * 蓝牙模块接线: 模块 VCC->VCC, GND->GND, TXD->P3.0, RXD->P3.1
 *
 * 数据包(手机 App 配置: 包头 1 字节 + 2 个数据字节 + 校验 1 字节 + 包尾 1 字节):
 *   A5 | CMD | SPEED | 校验 | 5A
 *   CMD   : 0=停止 1=前进 2=后退 3=左转 4=右转
 *   SPEED : 0=保持 1=加速一档 2=减速一档
 *   校验  : App 自动计算(累加和/异或均可, 固件都接受)
 *   按下移动键发对应 CMD, 松开发 00
 *   调速键按下时 SPEED 发 1/2, 松开以及平时必须发 0
 *
 * 控制逻辑:
 *   - 收到合法数据包立即执行对应动作
 *   - 左/右转是"内侧轮停止 + 外侧轮按 min(当前速度, MOTOR_TURN_PERCENT) 速度前进",
 *     按住左转键会持续左转, 松开(收到 0)立即停止
 *   - 速度档位: 30%~100%, 每按一次加减 10%, 上电默认 100%
 *   - 超过 RX_TIMEOUT_MS 没有合法数据包, 自动刹车(防止松开包丢失或蓝牙断连飞车)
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

/* 通信超时(毫秒):
 *   手机 App 按住按键期间会定时重复发送同一命令(心跳), 所以超时可以设得比较短。
 *   超过这个时间没有合法数据包 -> 刹车, 防止松开包丢失/蓝牙断连后小车一直跑。
 *   取值应略大于 App 的发送间隔(例如 App 每 100ms 发一次, 这里用 250 很安全);
 *   如果按住时出现"走走停停", 说明这个值小于 App 的发送间隔, 适当调大。
 *   改成 0 可以关闭自动刹车。
 */
#define RX_TIMEOUT_MS   250

/* ---------- 速度调节参数 ---------- */
#define SPEED_DEFAULT   100     /* 上电默认速度(%) */
#define SPEED_MIN       50      /* 最低速度(%): 再低可能只有一侧轮子转得动(单轮转弯) */
#define SPEED_MAX       100     /* 最高速度(%) */
#define SPEED_STEP      10      /* 每按一次调速键变化量(%) */

static unsigned char s_cmd = 0;                     /* 当前命令 0~4 */
static unsigned char s_runSpeed = SPEED_DEFAULT;    /* 当前设定速度 30~100 */
static unsigned char s_lastSpd = BT_SPEED_NONE;     /* 上一包的调速字节(边沿检测) */
static unsigned int  s_lastPacketMs = 0;            /* 上一帧合法数据包的时间 */

/*
 * 函数: Car_Execute
 * 功能: 按命令码执行动作, 并更新指示灯
 * 说明: 只在命令变化或速度变化时调用, 避免重复初始化;
 *       执行前先把当前速度下发给两侧电机
 */
static void Car_Execute(unsigned char cmd)
{
	Motor_SetSpeed(MOTOR_LEFT, s_runSpeed);
	Motor_SetSpeed(MOTOR_RIGHT, s_runSpeed);

	switch (cmd)
	{
	case BT_CMD_FORWARD:                /* 前进 */
		LED_L1 = 0;
		LED_L2 = 1;
		Motor_Forward();
		break;

	case BT_CMD_BACKWARD:               /* 后退 */
		LED_L1 = 1;
		LED_L2 = 1;
		Motor_Backward();
		break;

	case BT_CMD_LEFT:                   /* 左转(按住持续) */
		LED_L2 = 0;
		Motor_TurnLeft();
		break;

	case BT_CMD_RIGHT:                  /* 右转(按住持续) */
		LED_L2 = 1;
		Motor_TurnRight();
		break;

	default:                            /* 停止 */
		LED_L1 = 1;
		LED_L2 = 1;
		Motor_Stop();
		break;
	}
}

/*
 * 函数: Car_AdjustSpeed
 * 功能: 处理调速字节, 调整速度档位
 * 说明: 采用边沿触发, 只有调速字节发生变化时才动作一次:
 *         App 按住调速键期间会定时重复发包, 不会让速度持续飞涨;
 *         松开时 SPEED 回到 0, 下次按下(0->1/2)再次触发。
 *       速度调整后立即重新执行当前动作, 让新速度马上生效。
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
		Car_Execute(s_cmd);             /* 新速度立即生效 */
	}
}

void main(void)
{
	unsigned char cmd;
	unsigned char spd;
	unsigned int now;

	/* 上电先关灯(流水灯低电平点亮) */
	LED_L1 = 1;
	LED_L2 = 1;

	Motor_Init();               /* 电机停转, 启动 PWM */
	Tick_Init();                /* Timer2 1ms 时基 */
	BT_Init();                  /* 9600 波特率, 开接收中断 */

	while (1)
	{
		if (BT_Poll(&cmd, &spd))
		{
			s_lastPacketMs = Tick_GetMs();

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
#if (RX_TIMEOUT_MS > 0)
		else if (s_cmd != 0)
		{
			now = Tick_GetMs();
			if ((unsigned int)(now - s_lastPacketMs) > RX_TIMEOUT_MS)
			{
				s_cmd = 0;
				s_lastSpd = BT_SPEED_NONE;  /* 重新连接后按下调速键仍能触发 */
				LED_L1 = 1;
				LED_L2 = 1;
				Motor_Brake();      /* 超时急停 */
			}
		}
#endif
	}
}
