/*
 * bt.c - 蓝牙 6 字节数据包解析(模式 + 命令 + 调速)
 * 数据包: 0xA5 | MODE | CMD | SPEED | 校验 | 0x5A
 *   MODE  : 0=蓝牙控制 1=自巡航 2=循迹(两路红外跟黑线)
 *   CMD   : 0=停止 1=前进 2=后退 3=左转 4=右转
 *   SPEED : 0=保持 1=加速一档 2=减速一档
 *   校验  : App 自动计算的数据字节校验(MODE+CMD+SPEED 的累加和/异或),
 *           同时兼容旧版只校验 CMD+SPEED 或只校验 CMD 的方式
 *   包尾  : 0x5A
 * 解析方式: 主循环里逐字节走状态机, 不使用阻塞等待
 * 抗干扰: 校验或包尾不对时丢弃当前帧; 任何位置遇到 0xA5 都重新同步帧头,
 *         避免粘包、半包或干扰字节导致误动作; MODE/CMD/SPEED 都做范围校验
 */

#include "bt.h"
#include "uart.h"

#define BT_HEAD        0xA5
#define BT_TAIL        0x5A
#define BT_CMD_MAX     4
#define BT_SPEED_MAX   BT_SPEED_DOWN    /* 调速字节最大合法值(2) */

/* 解析状态 */
#define ST_WAIT_HEAD   0
#define ST_WAIT_MODE   1
#define ST_WAIT_CMD    2
#define ST_WAIT_SPEED  3
#define ST_WAIT_SUM    4
#define ST_WAIT_TAIL   5

static unsigned char s_state = ST_WAIT_HEAD;
static unsigned char s_mode = BT_MODE_BT;
static unsigned char s_cmd = 0;
static unsigned char s_speed = 0;

/*
 * 函数: BT_CheckSumOk
 * 功能: 判断校验字节是否合法
 * 说明: 优先按 3 个数据字节(MODE+CMD+SPEED)的累加和/异或校验;
 *       兼容旧版 2 字节(CMD+SPEED)与只校验 CMD 的方式
 */
static unsigned char BT_CheckSumOk(unsigned char sum)
{
	if (sum == (unsigned char)(s_mode + s_cmd + s_speed))
	{
		return 1;
	}
	if (sum == (unsigned char)(s_mode ^ s_cmd ^ s_speed))
	{
		return 1;
	}
	if (sum == (unsigned char)(s_cmd + s_speed))
	{
		return 1;
	}
	if (sum == (unsigned char)(s_cmd ^ s_speed))
	{
		return 1;
	}
	if (sum == s_cmd)
	{
		return 1;
	}
	return 0;
}

/*
 * 函数: BT_Init
 * 功能: 初始化串口, 复位解析状态机
 */
void BT_Init(void)
{
	s_state = ST_WAIT_HEAD;
	s_mode = BT_MODE_BT;
	s_cmd = 0;
	s_speed = 0;
	UART_Init();
}

/*
 * 函数: BT_Poll
 * 功能: 解析串口缓冲区里的字节, 收到完整合法数据包时返回 1
 * 参数: mode  - 输出, 运行模式(0~2)
 *       cmd   - 输出, 命令码(0~4)
 *       speed - 输出, 调速字节(0/1/2)
 * 返回: 1 = 收到一个合法数据包, 0 = 暂时没有
 */
unsigned char BT_Poll(unsigned char *mode, unsigned char *cmd, unsigned char *speed)
{
	unsigned char byte;

	while (UART_GetByte(&byte))
	{
		switch (s_state)
		{
		case ST_WAIT_HEAD:
			if (byte == BT_HEAD)
			{
				s_state = ST_WAIT_MODE;
			}
			break;

		case ST_WAIT_MODE:
			if (byte == BT_HEAD)            /* 连续包头, 重新开始 */
			{
				s_state = ST_WAIT_MODE;
			}
			else if (byte <= BT_MODE_MAX)
			{
				s_mode = byte;
				s_state = ST_WAIT_CMD;
			}
			else
			{
				s_state = ST_WAIT_HEAD;     /* 模式码非法, 丢弃 */
			}
			break;

		case ST_WAIT_CMD:
			if (byte == BT_HEAD)
			{
				s_state = ST_WAIT_MODE;     /* 遇到新包头, 重新同步 */
			}
			else if (byte <= BT_CMD_MAX)
			{
				s_cmd = byte;
				s_state = ST_WAIT_SPEED;
			}
			else
			{
				s_state = ST_WAIT_HEAD;     /* 命令码非法, 丢弃 */
			}
			break;

		case ST_WAIT_SPEED:
			if (byte == BT_HEAD)
			{
				s_state = ST_WAIT_MODE;
			}
			else if (byte <= BT_SPEED_MAX)
			{
				s_speed = byte;
				s_state = ST_WAIT_SUM;
			}
			else
			{
				s_state = ST_WAIT_HEAD;     /* 调速码非法, 丢弃 */
			}
			break;

		case ST_WAIT_SUM:
			if (byte == BT_HEAD)
			{
				s_state = ST_WAIT_MODE;
			}
			else if (BT_CheckSumOk(byte))
			{
				s_state = ST_WAIT_TAIL;
			}
			else
			{
				s_state = ST_WAIT_HEAD;     /* 校验错, 丢弃 */
			}
			break;

		case ST_WAIT_TAIL:
			if (byte == BT_TAIL)
			{
				s_state = ST_WAIT_HEAD;
				*mode = s_mode;
				*cmd = s_cmd;
				*speed = s_speed;
				return 1;                   /* 收到合法数据包 */
			}
			else if (byte == BT_HEAD)
			{
				s_state = ST_WAIT_MODE;     /* 包尾不对但可能是新包头 */
			}
			else
			{
				s_state = ST_WAIT_HEAD;
			}
			break;

		default:
			s_state = ST_WAIT_HEAD;
			break;
		}
	}

	return 0;
}
