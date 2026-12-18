#ifndef __LCD1602_H__
#define __LCD1602_H__

/*
 * lcd1602.h - LCD1602 字符液晶驱动(8 位并行接口)
 * 硬件: 板上 J6 接口: RS=P1.0, RW=P1.1, E=P2.5, D0~D7=P0
 * 用途: 调试时显示左右轮转速 / 目标转速 / PWM 占空比, 便于调开环补偿或 PID
 * 说明: 每次写操作先查忙标志(带超时), 没接 LCD 时初始化后自动标记不存在,
 *       之后刷新直接返回, 不会卡住主循环
 * 注意: RS/RW 和流水灯 L0/L1 共用 P1.0/P1.1, 使用 LCD 时不要再把
 *       P1.0/P1.1 当指示灯输出(见 main.c 的 STATUS_L1/L2 宏)
 */

/* 初始化 LCD(需在 Tick_Init() 之后调用; 无 LCD 时不阻塞) */
void LCD_Init(void);

/*
 * 函数: LCD_SetCursor
 * 功能: 设置显示坐标(光标位置)
 * 参数: x - 列 0~15, y - 行 0~1
 */
void LCD_SetCursor(unsigned char x, unsigned char y);

/*
 * 函数: LCD_ShowChar
 * 功能: 在当前光标位置显示一个字符, 光标自动右移
 * 参数: ch - 要显示的 ASCII 字符
 */
void LCD_ShowChar(unsigned char ch);

#endif
