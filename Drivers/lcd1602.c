/*
 * lcd1602.c - LCD1602 字符液晶驱动(8 位并行接口)
 * 硬件: 板上 J6 接口
 *   RS = P1.0, RW = P1.1, E = P2.5, D0~D7 = P0
 * 时序: 写命令/数据前先读忙标志 BF(D7), 忙则等; 带超时计数,
 *       若 LCD 没接/损坏(读回一直为忙), 标记 s_lcdPresent=0 后不再操作,
 *       避免主循环被卡死。
 * 注意: 本模块不使用固定长延时(初始化除外), 不会长时间占用主循环
 */

#include <REGX52.H>
#include <intrins.h>
#include "board_config.h"
#include "lcd1602.h"
#include "tick.h"

#define LCD_BUSY_TIMEOUT    80      /* 忙等待最多轮询次数(约 1~2ms), 防止无 LCD 时死等 */

static unsigned char s_lcdPresent = 0;  /* 1=检测到 LCD, 0=未接/超时 */

/*
 * 函数: LCD_DelaySmall
 * 功能: 很短延时, 满足 LCD 的 E/RS 建立与保持时间(11.0592MHz 下约几 us)
 */
static void LCD_DelaySmall(void)
{
	unsigned char i;

	for (i = 0; i < 4; i++)
	{
		_nop_();
	}
}

/*
 * 函数: LCD_DelayMs
 * 功能: 毫秒级延时(仅初始化时使用, 基于 Timer2 1ms 时基)
 */
static void LCD_DelayMs(unsigned int ms)
{
	unsigned int start;

	start = Tick_GetMs();
	while ((unsigned int)(Tick_GetMs() - start) < ms)
	{
	}
}

/*
 * 函数: LCD_WaitBusy
 * 功能: 等待 LCD 空闲(读忙标志 BF)
 * 返回: 1 = 空闲, 0 = 超时(LCD 未接或故障)
 */
static unsigned char LCD_WaitBusy(void)
{
	unsigned char i;
	unsigned char status;

	LCD_DATA = 0xFF;                /* 读之前先把 P0 置 1, 释放数据线 */
	LCD_RS = 0;
	LCD_RW = 1;

	for (i = 0; i < LCD_BUSY_TIMEOUT; i++)
	{
		LCD_E = 1;
		LCD_DelaySmall();
		status = LCD_DATA;      /* 必须在 E 为高时读: E 拉低后 LCD 会释放总线 */
		LCD_E = 0;

		if ((status & 0x80) == 0)
		{
			LCD_RW = 0;
			return 1;
		}
	}

	LCD_RW = 0;
	return 0;
}

/*
 * 函数: LCD_WriteRaw
 * 功能: 不检查忙标志, 直接向 LCD 写一个字节(仅初始化阶段使用)
 * 参数: value  - 要写的字节
 *       isData - 0=命令, 1=数据
 * 说明: 上电初始化时 LCD 尚未进入正常工作状态, 读忙标志可能一直为 1
 *       (之前实现会把 s_lcdPresent 清 0, 导致 LCD 永远不初始化/不显示);
 *       所以初始化按厂家时序: 不读忙, 每步固定延时
 */
static void LCD_WriteRaw(unsigned char value, unsigned char isData)
{
	LCD_DATA = value;
	if (isData)
	{
		LCD_RS = 1;
	}
	else
	{
		LCD_RS = 0;
	}
	LCD_RW = 0;
	LCD_DelaySmall();
	LCD_E = 1;
	LCD_DelaySmall();
	LCD_E = 0;
	LCD_DelaySmall();
}

/*
 * 函数: LCD_Write
 * 功能: 写一个命令或数据字节(先检查忙标志, 仅初始化完成后使用)
 * 参数: value  - 要写的字节
 *       isData - 0=命令, 1=数据
 */
static void LCD_Write(unsigned char value, unsigned char isData)
{
	if (!s_lcdPresent)
	{
		return;
	}

	if (!LCD_WaitBusy())
	{
		s_lcdPresent = 0;           /* 超时: 认为 LCD 未接, 以后不再刷新 */
		return;
	}
	LCD_WriteRaw(value, isData);
}

/*
 * 函数: LCD_Init
 * 功能: 初始化 LCD1602: 8 位接口、2 行显示、开显示、关光标、清屏
 * 说明: 需在 Tick_Init() 之后调用; 上电等待期间电机处于停止状态
 */
void LCD_Init(void)
{
	s_lcdPresent = 1;

	LCD_DATA = 0xFF;
	LCD_RS = 0;
	LCD_RW = 0;
	LCD_E = 0;

	LCD_DelayMs(50);                /* 等 LCD 上电复位稳定 */

	/* 初始化阶段不读忙标志(此时 LCD 可能未就绪/读忙不可靠), 用固定延时 */
	LCD_WriteRaw(0x38, 0);          /* 8 位数据口, 2 行, 5x8 点阵 */
	LCD_DelayMs(5);
	LCD_WriteRaw(0x38, 0);
	LCD_DelayMs(1);
	LCD_WriteRaw(0x38, 0);
	LCD_DelayMs(1);

	LCD_WriteRaw(0x08, 0);          /* 关显示 */
	LCD_DelayMs(1);
	LCD_WriteRaw(0x01, 0);          /* 清屏(需约 1.5ms) */
	LCD_DelayMs(2);
	LCD_WriteRaw(0x06, 0);          /* 地址自动加 1, 画面不移动 */
	LCD_DelayMs(1);
	LCD_WriteRaw(0x0C, 0);          /* 开显示, 不显示光标 */
	LCD_DelayMs(1);
}

/*
 * 函数: LCD_SetCursor
 * 功能: 设置显示坐标
 * 参数: x - 列 0~15, y - 行 0~1
 */
void LCD_SetCursor(unsigned char x, unsigned char y)
{
	unsigned char addr;

	if (x > 15)
	{
		x = 15;
	}

	if (y)
	{
		addr = (unsigned char)(0xC0 + x);   /* 第二行 DDRAM 起始 0x40 */
	}
	else
	{
		addr = (unsigned char)(0x80 + x);   /* 第一行 DDRAM 起始 0x00 */
	}

	LCD_Write(addr, 0);
}

/*
 * 函数: LCD_ShowChar
 * 功能: 在当前光标位置显示一个字符(光标自动后移)
 */
void LCD_ShowChar(unsigned char ch)
{
	LCD_Write(ch, 1);
}
