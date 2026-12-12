#include <REGX52.H>

/*
 * 点灯测试程序 (VS Code 编辑, Keil 查看)
 * 芯片: AT89C52 / STC89C52 等 8051
 * 现象: P2 口 8 个 LED 每约 0.5 秒 全亮 / 全灭 交替
 * 说明: 常见开发板 LED 接在 P2 口, 低电平点亮
 */

void Delay500ms(void)		// 约 500ms 延时 @ 12.000MHz 晶振
{
	unsigned char i, j, k;
	i = 4;
	j = 129;
	k = 119;
	do
	{
		do
		{
			while (--k);
		} while (--j);
	} while (--i);
}

void main(void)
{
	while (1)
	{
		P2 = 0x00;		// 输出低电平, LED 全亮
		Delay500ms();
		P2 = 0xFF;		// 输出高电平, LED 全灭
		Delay500ms();
	}
}
