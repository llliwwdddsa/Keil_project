/*
 * uart.c - 串口(蓝牙)接收驱动
 * 硬件: 蓝牙模块接 TTL 接口
 *      模块 TXD -> P3.0(RXD), 模块 RXD -> P3.1(TXD), VCC = 5V, GND
 * 说明: 接收使用 32 字节环形缓冲区:
 *       串口中断只负责把字节放进缓冲区, 主循环空闲时再取出来解析,
 *       这样电机运行、主循环忙的时候也不会丢命令
 */

#include <REGX52.H>
#include "uart.h"

#define UART_RX_SIZE   32
#define UART_RX_MASK   (UART_RX_SIZE - 1)

static volatile unsigned char s_rxBuf[UART_RX_SIZE];
static volatile unsigned char s_rxHead = 0;     /* 中断里写入 */
static volatile unsigned char s_rxTail = 0;     /* 主循环读取 */

/*
 * 函数: UART_Init
 * 功能: 配置 9600 波特率串口, 开启接收中断
 */
void UART_Init(void)
{
	s_rxHead = 0;
	s_rxTail = 0;

	SCON = 0x50;                     /* 串口模式1, 允许接收 */
	TMOD = (TMOD & 0x0F) | 0x20;     /* 定时器1: 模式2(8位自动重装) */
	TH1 = 0xFD;                      /* 11.0592MHz 晶振, 9600bps */
	TL1 = 0xFD;
	PCON &= 0x7F;                    /* SMOD = 0 */
	TR1 = 1;

	ES = 1;                          /* 使能串口中断 */
	EA = 1;
}

/*
 * 函数: UART_GetByte
 * 功能: 从环形缓冲区取一个字节
 * 返回: 1 = 取到, 0 = 缓冲区空
 */
unsigned char UART_GetByte(unsigned char *byte)
{
	if (s_rxHead == s_rxTail)
	{
		return 0;
	}

	*byte = s_rxBuf[s_rxTail];
	s_rxTail = (s_rxTail + 1) & UART_RX_MASK;
	return 1;
}

/*
 * 函数: UART_ISR
 * 功能: 串口中断, 把收到的字节放进环形缓冲区
 * 说明: 本程序只收不发, 所以不处理发送中断 TI
 */
void UART_ISR(void) interrupt 4
{
	unsigned char next;

	if (RI)
	{
		RI = 0;
		next = (s_rxHead + 1) & UART_RX_MASK;

		if (next != s_rxTail)            /* 缓冲区未满才写入 */
		{
			s_rxBuf[s_rxHead] = SBUF;
			s_rxHead = next;
		}
	}
}
