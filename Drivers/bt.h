#ifndef __BT_H__
#define __BT_H__

/*
 * bt.h - 蓝牙 4 字节数据包解析
 * 数据包: 0xA5 | CMD | 校验 | 0x5A
 *   CMD  : 0=停止 1=前进 2=后退 3=左转 4=右转
 *   校验 : 原数据字节之和的低 8 位(原数据只有 1 字节, 所以等于 CMD)
 *   包尾 : 0x5A
 */

#define BT_CMD_STOP        0
#define BT_CMD_FORWARD     1
#define BT_CMD_BACKWARD    2
#define BT_CMD_LEFT        3
#define BT_CMD_RIGHT       4

/* 初始化: 初始化串口并把解析状态机复位 */
void BT_Init(void);

/*
 * 函数: BT_Poll
 * 功能: 从串口缓冲区取字节并解析数据包(非阻塞)
 * 返回: 1 = 收到一个合法数据包(*cmd 为命令码), 0 = 暂时没有
 */
unsigned char BT_Poll(unsigned char *cmd);

#endif
