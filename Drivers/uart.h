#ifndef __UART_H__
#define __UART_H__

/*
 * uart.h - 串口(蓝牙)接收驱动接口
 * 硬件: HC-05/HC-06 等蓝牙模块接 TTL 接口
 *      模块 VCC -> VCC, GND -> GND
 *      模块 TXD -> P3.0(单片机 RXD), 模块 RXD -> P3.1(单片机 TXD)
 * 参数: 9600bps, 8 数据位, 无校验, 1 停止位(模块默认)
 */

/* 初始化串口(定时器1 产生 9600 波特率), 并开启接收中断 */
void UART_Init(void);

/*
 * 取一个接收到的字节
 * 返回: 1 = 取到数据(写入 *byte), 0 = 缓冲区为空
 */
unsigned char UART_GetByte(unsigned char *byte);

#endif
