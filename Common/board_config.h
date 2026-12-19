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
#define PWM_STEPS           40          /* 一个 PWM 周期 40 个时间片, 约 250Hz(占空比 2.5% 一级, 更细腻); 原 20=500Hz */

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
 * 当前实测(以小车前进方向定左右): 通道 A(J15) 驱动左轮, 通道 B(J16) 驱动右轮,
 * 所以这里保持 0。注意测速线左右对调了, 见 ENCODER_SWAP_LR。
 */
#define MOTOR_LEFT_CHANNEL  0

/* ---------- 单个轮子的方向修正 ----------
 * 如果某个轮子在"前进"时实际反转, 把对应宏改为 1(软件反相)
 * 当前实测: 两个电机的电源线极性都插反了 -> 前进/后退/左右转全部相反,
 *           所以这里都置 1。换回正确接线后改回 0 即可。
 */
#define MOTOR_LEFT_INVERT   1
#define MOTOR_RIGHT_INVERT  1

/* ---------- 前进方向的电平(来自厂家参考程序) ----------
 * 左轮: IN1(P1.2)=0, IN2(P1.3)=1 为前进
 * 右轮: IN3(P1.6)=1, IN4(P1.7)=0 为前进
 * 后退方向自动取反
 */
#define LEFT_FWD_IN1    0
#define LEFT_FWD_IN2    1
#define RIGHT_FWD_IN1   1
#define RIGHT_FWD_IN2   0

/* ---------- 转向速度(百分比 0~100) ----------
 * 左转: 左轮停止, 右轮按这个比例的速度前进; 右转反过来
 * 数值越小转得越慢, 越大转得越快
 * 注意: 数值太低(如 50)时, 电机可能因为 L293D 压降和负载转不起来,
 *       如果按左右转轮子不转, 先把这个值调大(80~100)再试
 */
#define MOTOR_TURN_PERCENT   80

/* ---------- LCD1602 调试显示(板上 J6 接口) ----------
 * 接口: RS=P1.0, RW=P1.1, E=P2.5, D0~D7=P0
 * 用途: 显示左右轮实测转速、目标转速、左右 PWM 占空比, 便于调 PID
 * 注意: RS/RW 与流水灯 L0/L1(P1.0/P1.1)复用, 开启 LCD 后 main.c 不再把
 *       P1.0/P1.1 当状态灯用; 建议拔掉流水灯跳线帽 J1 减少闪烁和负载
 */
#define LCD_DEBUG_ENABLE    1       /* 1=开启 LCD 速度显示; 0=关闭并恢复 L1/L2 状态灯 */
sbit LCD_RS = P1 ^ 0;               /* LCD 寄存器选择: 0=命令 1=数据 */
sbit LCD_RW = P1 ^ 1;               /* LCD 读写选择: 0=写 1=读 */
sbit LCD_E  = P2 ^ 5;               /* LCD 使能 */
#define LCD_DATA P0                 /* LCD 8 位数据口 */

/* ---------- 板载流水灯(P1 口, 低电平点亮) ----------
 * 注意: P1.2~P1.7 同时是电机方向控制线, 点灯测试时不要用它们
 *       L1/L2(P1.0/P1.1) 与 LCD 的 RS/RW 是同一组引脚
 */
#define LED_L1  LCD_RS
#define LED_L2  LCD_RW

/* ---------- 测速码盘(槽型光耦测速模块 MH-Sensor) ----------
 * 模块引脚: VCC->5V, GND->GND, D0->单片机外部中断脚, A0 不用
 * 码盘 20 格, 轮径约 6.5cm, 厂家结论: 1 个脉冲约走 1cm
 * 当前实测(以小车前进方向定左右):
 *   左轮测速 D0 -> P3.2(INT0)
 *   右轮测速 D0 -> P3.3(INT1)
 *   (与厂家注释的右/左相反, 所以下面 ENCODER_SWAP_LR 置 1)
 * 注意: 使用测速时必须拔掉底盘 J5 排线! 循迹传感器的 OUT1/OUT2 也接在
 *       P3.2/P3.3 上, 不拔会干扰测速脉冲; 板上 IR1838 也在 P3.2,
 *       测速时不要再用红外遥控
 */
#define ENCODER_SWAP_LR     1       /* 0=右轮接 INT0(P3.2)/左轮接 INT1(P3.3); 1=左右对调(当前接线) */
#define ENCODER_DISC_SLOTS  20      /* 码盘格数(每转脉冲数) */

/* ---------- 红外避障传感器(自巡航模式使用) ----------
 * 底盘 J5 的 OUT3/OUT4 -> 实验板 P3.4/P3.5:
 *   默认: 左避障 -> P3.5(OUT4), 右避障 -> P3.4(OUT3)
 *   输出低电平 = 检测到障碍(厂家程序"有信号为0")
 * 若实测左右相反(手挡左边却检测成右边), 把 OBSTACLE_SWAP_LR 置 1
 * 注意: P3.4/P3.5 与板上矩阵键盘共用, 自巡航运行中不要按板上按键
 */
#define OBSTACLE_SWAP_LR        0
#if (OBSTACLE_SWAP_LR == 0)
sbit OBSTACLE_LEFT  = P3 ^ 5;
sbit OBSTACLE_RIGHT = P3 ^ 4;
#else
sbit OBSTACLE_LEFT  = P3 ^ 4;
sbit OBSTACLE_RIGHT = P3 ^ 5;
#endif
#define OBSTACLE_BLOCKED_LEVEL  0   /* 低电平 = 有障碍 */

/* ---------- HC-SR04 超声波测距(自巡航模式使用) ----------
 * 硬件: 底盘 J4(HC-SR04 座) -> 实验板 P2.1(Trig) / P2.0(Echo)
 *       (与厂家代码 TX=P2_1(Trig), RX=P2_0(Echo) 一致)
 * 说明: P2.0/P2.1 同时经 10K 上拉接 PCF8591, 本项目不用 I2C, 不影响测距
 * 测距: Timer0 每 100us 对 Echo 高电平计数(与电机 PWM/舵机共用节拍),
 *       cm = ticks * 50 / 29, 160 tick(16ms≈2.75m)超时返回 255(远/无回波)
 */
sbit ULTRASONIC_TRIG = P2 ^ 1;      /* 触发 Trig */
sbit ULTRASONIC_ECHO = P2 ^ 0;      /* 回波 Echo */
#define ULTRASONIC_TIMEOUT_TICKS   160  /* Echo 超时计数(160*100us=16ms) */
#define ULTRASONIC_RISE_TIMEOUT_MS 5    /* 等 Echo 上升沿超时(ms), 模块未接也不卡死 */
#define ULTRASONIC_MIN_INTERVAL_MS 60   /* 两次触发最小间隔(ms), 模块要求 >60ms */
#define ULTRASONIC_DIST_FAR        255  /* 无效/无回波/超量程返回值(cm) */

/* ---------- 舵机云台(固定前向, 仅卡死时左右扫描) ----------
 * 信号线接实验板 P2.7(同厂家舵机例程 Sevro_moto_pwm = P2_7)
 * 舵机线色: 暗灰=GND, 红=VCC 4.8~5.2V, 橙黄=信号; 接反会烧舵机
 * 由 Timer0 100us 节拍内联产生 50Hz PWM(20ms 周期 = 200 片):
 *   5tick=0.5ms(左), 14tick=1.4ms(中), 23tick=2.3ms(右)
 * 默认 0: 5tick=左, 23tick=右(与厂家例程一致);
 * 若实物舵机左右方向相反, 把 SERVO_SWAP_LR 置 1 交换左右脉宽
 * 注意: P2.7 原为数码管 WE 锁存, 本项目不用数码管; 平时停在中位
 */
sbit SERVO_PWM = P2 ^ 7;
#define SERVO_PERIOD_TICKS      200     /* 20ms(50Hz) */
#define SERVO_CENTER_TICKS      14      /* 居中(约 1.4ms) */
#define SERVO_SWAP_LR           0       /* 0=5 左/23 右(默认); 1=交换(按实物方向调) */
#if (SERVO_SWAP_LR == 0)
#define SERVO_LEFT_TICKS        5
#define SERVO_RIGHT_TICKS       23
#else
#define SERVO_LEFT_TICKS        23
#define SERVO_RIGHT_TICKS       5
#endif
#define SERVO_MOVE_MIN_TICKS    5       /* 软件限幅, 防配置越界 */
#define SERVO_MOVE_MAX_TICKS    25

/* ---------- 自巡航避障转向映射 ----------
 * 0 = 正常: Motor_TurnLeft() 实车左转, Motor_TurnRight() 实车右转
 *     (当前小车直行 1.0 的蓝牙左右转已按此验证正常)
 * 1 = 交换(仅当以后改了电机接线/左右映射、实测转弯方向相反时改 1)
 * 实测自巡航时如果"哪边有障碍往哪边转", 检查这个宏; 当前应为 0
 */
#define AGV_TURN_SWAP_LR        0

/* ---------- 控制方式与开环速度补偿 ----------
 * CAR_USE_PID:
 *   1 = 双轮速度闭环 PID(用编码器测速反馈)
 *   0 = 开环控制: 速度档位直接作为 PWM 占空比, 用下面的左右补偿修正慢的一侧
 *
 * 开环补偿单位是"占空比百分点"(PWM 每级 2.5%), 正数=该轮加快, 负数=减慢;
 * 范围 -100 ~ +100, 实际生效值会被限幅到 0~100%。
 * 调法(与 LCD 显示的 L/R 对应实车左右一致):
 *   1) 补偿先全置 0, 前进直行看 LCD 第一行 L/R 转速: 数字小的一侧就是慢轮;
 *      小车前进往哪边偏, 就是哪边轮子慢
 *   2) 给慢轮加正补偿(如 +3、+5), 或给快轮加负补偿, 重新编译烧录
 *   3) 反复调到直行时 L/R 接近、车能走直; 倒车用 BWD 那组单独调
 * 注意: 改了接线/左右映射后, 这里的"左/右"仍指实车左右(与 LCD 一致)
 */
#define CAR_USE_PID             0

#define OPENLOOP_TRIM_L_FWD     5   /* 前进: 实车左轮补偿(百分点), 左轮偏慢先 +5 */
#define OPENLOOP_TRIM_R_FWD     0   /* 前进: 实车右轮补偿(百分点) */
#define OPENLOOP_TRIM_L_BWD     0   /* 后退: 实车左轮补偿(百分点), 实测倒车很直, 不加补偿 */
#define OPENLOOP_TRIM_R_BWD     0   /* 后退: 实车右轮补偿(百分点) */

/* ---------- 红外接收头 IR1838 ----------
 * 输出接 P3.2(INT0); 用遥控时必须拔掉底盘 J5 的 OUT1 -> P3.2 杜邦线
 */

#endif
