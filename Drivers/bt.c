/*
 * bt.c - 蓝牙 4 字节数据包解析
 * 数据包: 0xA5 | CMD | 校验 | 0x5A
 * 解析方式: 主循环里逐字节走状态机, 不使用阻塞等待
 * 抗干扰: 校验或包尾不对时丢弃当前帧; 任何位置遇到 0xA5 都重新同步帧头,
 *         避免粘包、半包或干扰字节导致误动作
 */

#include "bt.h"
#include "uart.h"

#define BT_HEAD        0xA5
#define BT_TAIL        0x5A
#define BT_CMD_MAX     4

/* 解析状态 */
#define ST_WAIT_HEAD   0
#define ST_WAIT_CMD    1
#define ST_WAIT_SUM    2
#define ST_WAIT_TAIL   3

static unsigned char s_state = ST_WAIT_HEAD;
static unsigned char s_cmd = 0;
static unsigned char s_sum = 0;

/*
 * 函数: BT_Init
 * 功能: 初始化串口, 复位解析状态机
 */
void BT_Init(void)
{
	s_state = ST_WAIT_HEAD;
	UART_Init();
}

/*
 * 函数: BT_Poll
 * 功能: 解析串口缓冲区里的字节, 收到完整合法数据包时返回 1
 */
unsigned char BT_Poll(unsigned char *cmd)
{
	unsigned char byte;

	while (UART_GetByte(&byte))
	{
		switch (s_state)
		{
		case ST_WAIT_HEAD:
			if (byte == BT_HEAD)
			{
				s_state = ST_WAIT_CMD;
			}
			break;

		case ST_WAIT_CMD:
			if (byte == BT_HEAD)            /* 连续包头, 重新开始 */
			{
				s_state = ST_WAIT_CMD;
			}
			else if (byte <= BT_CMD_MAX)
			{
				s_cmd = byte;
				s_sum = byte;               /* 一个数据字节, 校验值就是它本身 */
				s_state = ST_WAIT_SUM;
			}
			else
			{
				s_state = ST_WAIT_HEAD;     /* 命令码非法, 丢弃 */
			}
			break;

		case ST_WAIT_SUM:
			if (byte == BT_HEAD)
			{
				s_state = ST_WAIT_CMD;      /* 遇到新包头, 重新同步 */
			}
			else if (byte == s_sum)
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
				*cmd = s_cmd;
				return 1;                   /* 收到合法数据包 */
			}
			else if (byte == BT_HEAD)
			{
				s_state = ST_WAIT_CMD;      /* 包尾不对但可能是新包头 */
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
