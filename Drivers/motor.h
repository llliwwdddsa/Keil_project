#ifndef __MOTOR_H__
#define __MOTOR_H__

/*
 * motor.h - L293D 双电机驱动模块接口
 * 硬件: ZY-1 小车底盘, L293D(U1), 引脚见 Common/board_config.h
 * 功能: 前进/后退/原地左转/原地右转/停止/刹车, 以及 0~100% 调速
 *
 * 用法:
 *   Motor_Init();
 *   Motor_SetSpeed(MOTOR_LEFT, 80);   // 可选, 设置单侧速度
 *   Motor_Forward();
 *   Motor_Stop();
 */

#define MOTOR_LEFT   0
#define MOTOR_RIGHT  1

/* 初始化: 电机保持停止, 并启动 PWM 定时器 */
void Motor_Init(void);

/* 设置单侧速度, percent 范围 0~100(超过 100 按 100 处理) */
void Motor_SetSpeed(unsigned char motor, unsigned char percent);

/* 两轮正转, 小车前进 */
void Motor_Forward(void);

/* 两轮反转, 小车后退 */
void Motor_Backward(void);

/* 左转: 左轮停止, 右轮按 min(当前速度, MOTOR_TURN_PERCENT) 前进 */
void Motor_TurnLeft(void);

/* 右转: 右轮停止, 左轮按 min(当前速度, MOTOR_TURN_PERCENT) 前进 */
void Motor_TurnRight(void);

/* 停止: 关闭 EN, 电机自由滑行 */
void Motor_Stop(void);

/* 刹车: L293D 两输出同时拉高, 电机快速制动 */
void Motor_Brake(void);

#endif
