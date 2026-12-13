#ifndef __BT_H__
#define __BT_H__

/*
 * bt.h - 蓝牙 5 字节数据包解析
 * 数据包: 0xA5 | CMD | SPEED | 校验 | 0x5A
 *   CMD   : 0=停止 1=前进 2=后退 3=左转 4=右转
 *   SPEED : 0=保持 1=加速一档 2=减速一档
 *   校验  : 兼容 App 的累加和 / 异或 / 只校验 CMD 三种方式
 *   包尾  : 0x5A
 *
 * App 配置要求:
 *   1. 移动键: 按下发对应 CMD, 松开发 0
 *   2. 调速键: 加速键按下 SPEED=1, 减速键按下 SPEED=2,
 *      两个键松开(以及平时)SPEED 必须发 0, 否则松开后还会继续加减速
 */

#define BT_CMD_STOP        0
#define BT_CMD_FORWARD     1
#define BT_CMD_BACKWARD    2
#define BT_CMD_LEFT        3
#define BT_CMD_RIGHT       4

#define BT_SPEED_NONE      0
#define BT_SPEED_UP        1
#define BT_SPEED_DOWN      2

/* 初始化: 初始化串口并把解析状态机复位 */
void BT_Init(void);

/*
 * 函数: BT_Poll
 * 功能: 从串口缓冲区取字节并解析数据包(非阻塞)
 * 参数: cmd   - 输出, 命令码
 *       speed - 输出, 调速字节(0/1/2)
 * 返回: 1 = 收到一个合法数据包, 0 = 暂时没有
 */
unsigned char BT_Poll(unsigned char *cmd, unsigned char *speed);

#endif
