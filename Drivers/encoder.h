#ifndef __ENCODER_H__
#define __ENCODER_H__

/*
 * encoder.h - 测速码盘(槽型光耦)驱动接口
 * 硬件: 两个 MH-Sensor 测速模块, D0 输出接外部中断脚:
 *       右轮 D0 -> P3.2(INT0), 左轮 D0 -> P3.3(INT1)
 *       可用 board_config.h 的 ENCODER_SWAP_LR 对调左右
 * 原理: 码盘每转过一格, D0 产生一个下降沿; 外部中断里读取 1ms 时基
 *       记录脉冲时刻并算出周期, 主循环只读结果; 同时累计脉冲总数,
 *       供避障估算后退距离(1脉冲约1cm)和检测转弯堵转。
 * 注意: 必须在 Tick_Init() 之后调用 Encoder_Init();
 *       循迹传感器已改接 P3.6/P3.7, P3.2/P3.3 专用于码盘, 各模式共用不再换线
 */

#define ENC_LEFT    0
#define ENC_RIGHT   1

/* 初始化: 复位测速状态, 打开外部中断0/1 下降沿触发 */
void Encoder_Init(void);

/*
 * 函数: Encoder_GetSpeedPps
 * 功能: 取某侧车轮当前速度
 * 参数: wheel - ENC_LEFT / ENC_RIGHT
 *       nowMs - 当前毫秒计数(Tick_GetMs())
 * 返回: 速度(脉冲/秒); 长时间没有脉冲(停转)返回 0
 */
unsigned int Encoder_GetSpeedPps(unsigned char wheel, unsigned int nowMs);

/*
 * 函数: Encoder_GetPulseCount
 * 功能: 取某侧车轮自初始化以来的累计脉冲数
 * 参数: wheel - ENC_LEFT / ENC_RIGHT
 * 返回: 16 位累计脉冲数; 调用者用两次采样差值估算距离
 * 说明: 脉冲计数不区分正反转; 关中断读取保证 16 位一致
 */
unsigned int Encoder_GetPulseCount(unsigned char wheel);

#endif
