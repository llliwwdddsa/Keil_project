#ifndef __BT_H__
#define __BT_H__

/*
 * bt.h - 蓝牙 6 字节数据包解析(模式 + 命令 + 调速)
 * 数据包: 0xA5 | MODE | CMD | SPEED | 校验 | 0x5A
 *   MODE  : 0=蓝牙控制(默认) 1=自巡航 2=循迹(两路红外跟黑线)
 *   CMD   : 0=停止 1=前进 2=后退 3=左转 4=右转
 *   SPEED : 0=保持 1=加速一档 2=减速一档
 *   校验  : App 自动计算; 固件兼容 MODE+CMD+SPEED 的累加和/异或,
 *           以及旧版 CMD+SPEED / 仅 CMD 校验方式
 *   包尾  : 0x5A
 *
 * App 配置要求:
 *   1. 数据字节改为 3 个: BYTE0=MODE, BYTE1=CMD, BYTE2=SPEED
 *   2. 移动键: MODE 保持 0, 按下发对应 CMD, 松开发 0
 *   3. 调速键: MODE 保持 0, 加速键按下 SPEED=1, 减速键按下 SPEED=2,
 *      两个键松开(以及平时)SPEED 必须发 0, 否则松开后还会继续加减速
 *   4. 模式键: MODE 发 0/1/2 切换蓝牙/自巡航/循迹;
 *      自巡航/循迹模式下 CMD/SPEED 被忽略, 航迹由对应状态机自动控制
 */

#define BT_MODE_BT        0     /* 蓝牙遥控(上电默认) */
#define BT_MODE_AUTO      1     /* 自巡航: 自动前进 + 红外避障 */
#define BT_MODE_LINE      2     /* 循迹: 两路红外跟黑线 */
#define BT_MODE_MAX       2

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
 * 参数: mode  - 输出, 运行模式(0/1/2)
 *       cmd   - 输出, 命令码(0~4)
 *       speed - 输出, 调速字节(0/1/2)
 * 返回: 1 = 收到一个合法数据包, 0 = 暂时没有
 */
unsigned char BT_Poll(unsigned char *mode, unsigned char *cmd, unsigned char *speed);

#endif
