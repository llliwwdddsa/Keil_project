#ifndef __IR_H__
#define __IR_H__

/*
 * ir.h - IR1838 红外接收(NEC 协议)驱动接口
 * 硬件: 板载红外接收头 IR1838, 输出接 P3.2(INT0)
 * 注意: 使用遥控时必须拔掉底盘 J5 上 OUT1 -> P3.2 的杜邦线,
 *       否则底盘比较器输出会和红外接收头争用同一根线, 导致收不到信号
 *
 * 键码为标准 Car MP3 NEC 遥控器命令码, 与厂家"红外摇控器编码说明图"一致
 */

#define IR_KEY_0        0x16
#define IR_KEY_1        0x0C
#define IR_KEY_2        0x18    /* 前进 */
#define IR_KEY_3        0x5E
#define IR_KEY_4        0x08    /* 左转 */
#define IR_KEY_5        0x1C    /* 停止 */
#define IR_KEY_6        0x5A    /* 右转 */
#define IR_KEY_7        0x42
#define IR_KEY_8        0x52    /* 后退 */
#define IR_KEY_9        0x4A

/* 初始化红外接收(INT0 下降沿 + 定时器1 计时) */
void IR_Init(void);

/* 读取一次新按键: 返回键码, 没有新按键时返回 0 */
unsigned char IR_GetKey(void);

#endif
