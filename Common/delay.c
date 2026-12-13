/*
 * delay.c - 软件延时
 * 说明: 按 11.0592MHz 晶振、12T 模式估算, 只用于演示等场合;
 *       实际精度受优化等级和中断影响, 不用于精确计时
 */

#include "delay.h"

/*
 * 函数: Delay_ms
 * 功能: 延时约 ms 毫秒
 * 参数: ms - 毫秒数
 * 返回: 无
 * 注意: 阻塞式延时, 延时期间 PWM 中断照常工作, 电机不会停
 */
void Delay_ms(unsigned int ms)
{
	unsigned char i, j;

	while (ms--)
	{
		i = 2;
		j = 239;
		do
		{
			while (--j);
		} while (--i);
	}
}
