#ifndef __BOARD_CONFIG_H__
#define __BOARD_CONFIG_H__

/*
 * board_config.h - 板级配置(引脚与常量集中定义)
 * 硬件: ZY-1 开发板 + ZY-1 小车底盘(L293D 电机驱动)
 * 说明: 换接线/换板子时只改这个文件, 其他模块不要直接操作引脚
 */

#include <REGX52.H>

/* ---------- 时钟与 PWM ---------- */
#define FOSC_MHZ            11.0592     /* 板上晶振 11.0592MHz */
#define PWM_TICK_US         100         /* PWM 时间片约 100us(定时器0 每 100us 中断一次) */
#define PWM_STEPS           20          /* 一个 PWM 周期 20 个时间片, 约 500Hz */

/* ---------- L293D 电机驱动引脚(底盘原理图) ----------
 * 通道 A: EN1=P1.4, IN1=P1.2, IN2=P1.3 -> 输出 OTU1/OTU2(J15)
 * 通道 B: EN2=P1.5, IN3=P1.6, IN4=P1.7 -> 输出 OTU3/OTU4(J16)
 */
sbit MOTOR_A_EN  = P1 ^ 4;
sbit MOTOR_A_IN1 = P1 ^ 2;
sbit MOTOR_A_IN2 = P1 ^ 3;

sbit MOTOR_B_EN  = P1 ^ 5;
sbit MOTOR_B_IN3 = P1 ^ 6;
sbit MOTOR_B_IN4 = P1 ^ 7;

/* ---------- 左右轮与 L293D 通道的对应关系 ----------
 * 0 = 左轮接通道 A(J15), 右轮接通道 B(J16)
 * 1 = 左右互换
 * 如果装反导致左右转向相反, 只改这里, 不用重新接线
 */
#define MOTOR_LEFT_CHANNEL  0

/* ---------- 单个轮子的方向修正 ----------
 * 如果某个轮子在"前进"时实际反转, 把对应宏改为 1(软件反相)
 */
#define MOTOR_LEFT_INVERT   0
#define MOTOR_RIGHT_INVERT  0

/* ---------- 前进方向的电平(来自厂家参考程序) ----------
 * 左轮: IN1(P1.2)=0, IN2(P1.3)=1 为前进
 * 右轮: IN3(P1.6)=1, IN4(P1.7)=0 为前进
 * 后退方向自动取反
 */
#define LEFT_FWD_IN1    0
#define LEFT_FWD_IN2    1
#define RIGHT_FWD_IN1   1
#define RIGHT_FWD_IN2   0

/* ---------- 差速转向参数(百分比 0~100) ----------
 * 左转时: 左轮速度 = 当前速度 * MOTOR_STEER_PERCENT / 100, 右轮保持当前速度
 * 右转时反过来;数值越小转弯越急, 越大越平缓
 */
#define MOTOR_STEER_PERCENT   30

/* ---------- 板载流水灯(P1 口, 低电平点亮) ----------
 * 注意: P1.2~P1.7 同时是电机方向控制线, 点灯测试时不要用它们
 */
sbit LED_L1 = P1 ^ 0;
sbit LED_L2 = P1 ^ 1;

/* ---------- 红外接收头 IR1838 ----------
 * 输出接 P3.2(INT0); 用遥控时必须拔掉底盘 J5 的 OUT1 -> P3.2 杜邦线
 */

#endif
