/*
 * main.c - 蓝牙遥控小车(4 字节定长帧 + 按住/松开控制)
 * 蓝牙模块接线: 模块 VCC->VCC, GND->GND, TXD->P3.0, RXD->P3.1
 *
 * 数据包(手机 App 配置: 包头 1 字节 + 1*byte + 校验 1 字节 + 包尾 1 字节):
 *   A5 | CMD | 校验 | 5A
 *   CMD: 0=停止 1=前进 2=后退 3=左转 4=右转
 *   校验 = CMD(原数据只有一个字节)
 *   按下按键发对应命令, 松开按键发 00
 *
 * 控制逻辑:
 *   - 收到合法数据包立即执行对应动作
 *   - 左/右转是"内侧轮停止 + 外侧轮按 MOTOR_TURN_PERCENT 速度前进",
 *     按住左转键会持续左转, 松开(收到 0)立即停止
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

static unsigned char s_cmd = 0;             /* 当前命令 0~4 */
static unsigned int  s_lastPacketMs = 0;    /* 上一帧合法数据包的时间 */

/*
 * 函数: Car_Execute
 * 功能: 按命令码执行动作, 并更新指示灯
 * 说明: 只在命令变化时调用, 避免重复初始化
 */
static void Car_Execute(unsigned char cmd)
{
	switch (cmd)
	{
	case BT_CMD_FORWARD:                /* 前进 */
		LED_L1 = 0;
		LED_L2 = 1;
		Motor_SetSpeed(MOTOR_LEFT, 100);
		Motor_SetSpeed(MOTOR_RIGHT, 100);
		Motor_Forward();
		break;

	case BT_CMD_BACKWARD:               /* 后退 */
		LED_L1 = 1;
		LED_L2 = 1;
		Motor_SetSpeed(MOTOR_LEFT, 100);
		Motor_SetSpeed(MOTOR_RIGHT, 100);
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

void main(void)
{
	unsigned char cmd;
	unsigned int now;

	/* 上电先关灯(流水灯低电平点亮) */
	LED_L1 = 1;
	LED_L2 = 1;

	Motor_Init();               /* 电机停转, 启动 PWM */
	Tick_Init();                /* Timer2 1ms 时基 */
	BT_Init();                  /* 9600 波特率, 开接收中断 */

	while (1)
	{
		if (BT_Poll(&cmd))
		{
			s_lastPacketMs = Tick_GetMs();

			if (cmd != s_cmd)   /* 命令变化才执行, 重复包只刷新超时 */
			{
				s_cmd = cmd;
				Car_Execute(s_cmd);
			}
		}
#if (RX_TIMEOUT_MS > 0)
		else if (s_cmd != 0)
		{
			now = Tick_GetMs();
			if ((unsigned int)(now - s_lastPacketMs) > RX_TIMEOUT_MS)
			{
				s_cmd = 0;
				LED_L1 = 1;
				LED_L2 = 1;
				Motor_Brake();      /* 超时急停 */
			}
		}
#endif
	}
}
