#ifndef __PID_H__
#define __PID_H__

/*
 * pid.h - 电机速度闭环 PID 控制器(整数定点, 不使用浮点)
 * 单位: 目标/反馈速度均为"脉冲/秒", 输出为 PWM 占空比 0~100
 * 定点: 系数统一放大 PID_SCALE(100) 倍, 例如 PID_KP=50 表示 0.50
 * 用法: 每个固定控制周期(见 main.c 的 PID_PERIOD_MS)调用一次 PID_Update;
 *       停车/换向/换档时调用 PID_Reset 清积分并设定初始输出(一般等于前馈档位)
 *
 * 稳定性设计(解决小车"一顿一顿"、超调后掉死区单轮不转):
 *   1. 较小的 Kp/Ki: 之前 Kp=1.5 误差稍大就把占空比打个大跳变, 电机猛冲超速,
 *      回调时占空比又掉到电机死区以下(转不动), 于是转-停-转振荡
 *   2. PID_SLEW_STEP 斜率限制: 每个控制周期占空比最多变化 ±4%,
 *      即使误差很大也是平滑加减速, 不会猛冲猛降
 *   3. 抗积分饱和: 输出饱和且误差同向时不继续累积积分
 *   4. 微分项默认关闭(KD=0): 测速是整数脉冲/秒且有 ±1 量化跳动,
 *      微分会放大噪声反而抖; 需要时可改为 PID_KD=5~10 试
 *
 * 调参建议:
 *   - 响应太慢/跟不上: 稍微加大 PID_KP 或 PID_KI
 *   - 来回振荡: 减小 PID_KP 或 PID_KI, 或减小 PID_SLEW_STEP
 *   - 稳定后总差一点: 加大 PID_KI
 */

#define PID_SCALE       100     /* 定点放大倍数 */
#define PID_KP          50      /* 比例系数 x100: 0.50 */
#define PID_KI          15      /* 积分系数 x100: 0.15(每个控制周期累积) */
#define PID_KD          0       /* 微分系数 x100: 0=关闭, 需要时可改 5~10 */
#define PID_I_LIMIT     300     /* 积分限幅, 防止堵转时积分积累过大导致恢复后超调 */
#define PID_SLEW_STEP   4       /* 每周期占空比最大变化量(%), 防止猛冲猛降 */

typedef struct
{
	int integral;           /* 积分累计 */
	int prevError;          /* 上一次误差 */
	unsigned char out;      /* 当前输出占空比 0~100(用于斜率限制) */
} PID_State;

/*
 * 函数: PID_Reset
 * 功能: 复位 PID 状态(积分清零, 输出设为初始值)
 * 参数: pid        - PID 状态
 *       initialOut - 初始输出占空比 0~100, 一般填当前前馈档位百分比
 * 说明: 初始输出必须与电机此刻实际占空比一致, 斜率限制才能从正确起点开始
 */
void PID_Reset(PID_State *pid, unsigned char initialOut);

/*
 * 函数: PID_Update
 * 功能: 执行一次 PID 计算
 * 参数: pid         - PID 状态
 *       target      - 目标速度(脉冲/秒)
 *       measured    - 实测速度(脉冲/秒)
 *       feedforward - 前馈占空比(0~100), 一般填当前速度档位百分比
 * 返回: PWM 占空比 0~100(已限幅并做斜率限制)
 * 说明: 输出 = 前馈 + P + I + D, 经限幅和每周期 ±PID_SLEW_STEP% 斜率限制
 */
unsigned char PID_Update(PID_State *pid, int target, int measured, int feedforward);

#endif
