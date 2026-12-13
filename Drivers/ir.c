/*
 * ir.c - IR1838 红外接收(NEC 协议)驱动
 * 硬件: 板载 IR1838, 输出接 P3.2(INT0), 空闲为高电平
 * 原理: INT0 下降沿中断, 用定时器1 记录相邻下降沿的时间间隔:
 *       - 约 13.5ms: 引导码
 *       - 约 1.1ms : 数据位 0
 *       - 约 2.25ms: 数据位 1
 *       一帧 32 位: 地址 + 地址反码 + 命令 + 命令反码(低位先传)
 *       接收完成后校验"命令 == ~命令反码", 有效才置新按键标志
 * 定时器分工: 定时器0 给电机 PWM 用, 定时器1 专用于红外计时(自由运行)
 */

#include <REGX52.H>
#include "ir.h"

/* 时间阈值(单位: 定时器计数; 11.0592MHz, 12T, 1 计数约 1.085us) */
#define IR_LEADER_MIN     12000     /* 约 13.0ms */
#define IR_LEADER_MAX     15000     /* 约 16.3ms */
#define IR_DATA_MIN       600       /* 约 0.65ms */
#define IR_DATA_MAX       3000      /* 约 3.26ms */
#define IR_BIT_THRESHOLD  1550      /* 约 1.68ms: 小于为 0, 大于为 1 */

static volatile unsigned char  s_state = 0;     /* 0=等引导码, 1=收数据 */
static volatile unsigned char  s_bitCount = 0;
static volatile unsigned char  s_bytes[4];
static volatile unsigned int   s_lastTime = 0;
static volatile unsigned char  s_key = 0;
static volatile unsigned char  s_ready = 0;

/*
 * 函数: IR_ReadTimer1
 * 功能: 安全读取定时器1 当前值(防止高字节进位导致读数错位)
 */
static unsigned int IR_ReadTimer1(void)
{
	unsigned char h1, l1, h2;

	do
	{
		h1 = TH1;
		l1 = TL1;
		h2 = TH1;
	} while (h1 != h2);

	return ((unsigned int)h1 << 8) | l1;
}

/*
 * 函数: IR_ResetFrame
 * 功能: 收到引导码后, 清空本帧数据, 开始接收 32 位
 */
static void IR_ResetFrame(void)
{
	s_state = 1;
	s_bitCount = 0;
	s_bytes[0] = 0;
	s_bytes[1] = 0;
	s_bytes[2] = 0;
	s_bytes[3] = 0;
}

/*
 * 函数: IR_Init
 * 功能: 初始化 INT0 下降沿中断, 启动定时器1 作为计时基准
 */
void IR_Init(void)
{
	s_state = 0;
	s_bitCount = 0;
	s_key = 0;
	s_ready = 0;

	IT0 = 1;                        /* INT0 下降沿触发 */
	EX0 = 1;                        /* 使能 INT0 中断 */

	TMOD = (TMOD & 0x0F) | 0x10;    /* 定时器1: 模式1(16 位) */
	TH1 = 0;
	TL1 = 0;
	TR1 = 1;                        /* 自由运行, 只作计时 */

	EA = 1;
}

/*
 * 函数: IR_GetKey
 * 功能: 读取一次新按键
 * 返回: 键码; 没有新按键时返回 0
 */
unsigned char IR_GetKey(void)
{
	unsigned char key;

	if (!s_ready)
	{
		return 0;
	}

	EA = 0;                         /* 读取期间关中断, 防止数据被改写 */
	key = s_key;
	s_ready = 0;
	EA = 1;

	return key;
}

/*
 * 函数: INT0_ISR
 * 功能: INT0 下降沿中断, 完成 NEC 协议解码
 */
void INT0_ISR(void) interrupt 0
{
	unsigned int now;
	unsigned int dt;
	unsigned char idx;
	unsigned char bitMask;

	now = IR_ReadTimer1();
	dt = now - s_lastTime;
	s_lastTime = now;

	if (s_state == 0)
	{
		/* 等待引导码: 约 13.5ms 的长间隔 */
		if ((dt > IR_LEADER_MIN) && (dt < IR_LEADER_MAX))
		{
			IR_ResetFrame();
		}
		return;
	}

	/* 数据位: 按间隔长度区分 0 / 1 */
	if ((dt > IR_DATA_MIN) && (dt < IR_DATA_MAX))
	{
		idx = s_bitCount >> 3;
		bitMask = (unsigned char)(1 << (s_bitCount & 7));

		if (dt > IR_BIT_THRESHOLD)
		{
			s_bytes[idx] |= bitMask;     /* 位 1 */
		}

		s_bitCount++;

		if (s_bitCount >= 32)
		{
			s_state = 0;

			/* 校验命令字节与命令反码 */
			if (s_bytes[2] == (unsigned char)(~s_bytes[3]))
			{
				s_key = s_bytes[2];
				s_ready = 1;
			}
		}
	}
	else
	{
		/* 间隔异常, 丢弃本帧 */
		s_state = 0;
	}
}
