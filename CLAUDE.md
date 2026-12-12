# CLAUDE.md

> 本文件是本项目的开发说明与代码规范,供 Claude Code 以及所有开发者参考。
> **修改任何代码之前,请先完整读一遍本文件。**

## 1. 项目概述

- **项目**: AGV 智能小车(基于 51 单片机)
- **目标功能**: 前进 / 后退 / 左转 / 右转 / 停止 / 避障;后续可扩展循迹、调速、遥控等
- **目标芯片**: AT89C52(与 STC89C52 指令与寄存器兼容;若实物是 STC89C52,编译仍按 AT89C52)
- **开发语言**: C51(Keil C51 编译器),不支持 C99 及之后的新语法特性

## 2. 开发环境

| 项目 | 说明 |
| --- | --- |
| 编译器 | Keil C51 V9.54,位于 `D:\Keil_51\C51\BIN` |
| Keil 工程 | `project.uvproj`,芯片 AT89C52,RAM=SMALL / ROM=LARGE,自动生成 HEX |
| EIDE 工程 | `.eide/eide.yml`,工具链 Keil_C51,输出目录 `build/`,deviceName 已设为 AT89C52 |
| 下载方式 | 板子若为 STC89C52:用 STC-ISP 串口下载;AT89C52 需专用编程器 |

**注意**: EIDE 的 C51 工程没有图形化的"选择芯片"入口(芯片型号只存在于 Keil 工程),
不要试图在 EIDE 界面里改芯片;两边的编译参数以现有配置为准,不要擅自改动。

### 2.1 构建验证

每次改完代码都必须构建通过(**0 Error / 0 Warning**),不能只"看起来对":

```bash
# 方式一:Keil uVision 命令行构建
"D:/Keil_51/UV4/UV4.exe" -b project.uvproj -j0 -o build_keil.log

# 方式二:EIDE 命令行构建
"C:/Users/34518/.vscode/extensions/cl.eide-3.27.2/res/tools/win32/unify_builder/unify_builder.exe" -p "build/Target 1/builder.params"
```

`Objects/`(Keil)和 `build/`(EIDE)是构建产物:不要手动修改,不要提交到版本库。

### 2.2 源文件编码与工程文件同步

- 所有 `.c` / `.h` 源文件使用 **GBK 编码 + CRLF 换行**,与现有文件一致;
  否则 Keil 里中文注释会乱码。(VS Code 工作区已开启 `files.autoGuessEncoding`,可以正常显示 GBK)
- 用默认 UTF-8 写文件后,必须转换:
  `python -c "p=r'文件路径';s=open(p,encoding='utf-8').read();open(p,'w',encoding='gbk',newline='\r\n').write(s)"`
- **新增源文件后必须同时同步到两个工程**,并在两边都构建通过:
  1. `project.uvproj`:在对应 Group 中添加该文件
  2. `.eide/eide.yml`:在 virtualFolder 中加入该文件(或通过 srcDirs 纳入目录)

## 3. 代码规范(硬性要求)

### 3.1 注释

- 每个文件头部注释:模块名、功能简介、依赖的硬件/引脚
- 每个函数注释:功能、参数含义、返回值、副作用或注意事项
- 寄存器操作、硬件时序、协议步骤必须写清"为什么这样做"
- 注释用**中文**,代码标识符用英文;代码改动时注释同步更新,不留过期注释

### 3.2 可读性

- 命名采用 `模块_动作()` 形式,如 `Motor_Forward()`、`Motor_SetSpeed()`、`Sensor_GetDistance()`
- 引脚、阈值、速度等用宏或常量定义,禁止魔法数(例如 `P1 = 0x0A` 必须说明含义)
- 单个函数控制在约 50 行以内,过长就拆分
- 缩进、括号风格与现有代码保持一致(Tab,显示宽度 4)
- 复杂逻辑(避障策略、状态机)先用文字或状态表描述,再实现

### 3.3 模块化

- 一个硬件外设对应一个模块(`.c` + `.h` 成对),职责单一
- 分层原则:
  - `Drivers/`:只做硬件驱动(引脚读写、时序),不包含业务判断
  - `App/`:业务逻辑(运动状态机、避障策略),**不允许直接操作引脚**
  - `Common/`:引脚定义、延时、通用宏
- `main.c` 只负责:初始化 → 主循环调度;不写具体驱动细节
- 所有引脚映射集中在 `Common/board_config.h`,换接线时只改这一处
- 头文件使用 include guard,只放声明;模块内部变量/函数用 `static`
- 模块之间只通过 `.h` 中声明的接口通信,不互相 `extern` 内部变量

### 3.4 51 / C51 限制

- RAM 很小(AT89C52 共 256B,可直接寻址 128B):**禁止 malloc/free**,少用大数组
- 避免浮点运算,用整数或定点运算
- 中断服务函数尽量短;与中断共享的变量加 `volatile`;不用不可重入函数
- 主循环避免长时间阻塞;延时只用于初始化等必要场合
- 代码总大小不超过 8KB Flash
- 优先使用 `unsigned char` / `unsigned int` / `bit`,节省空间

### 3.5 安全与可靠性

- 避障优先级最高:任何状态下检测到障碍,立即停车
- 上电初始化时先把电机置为停止,再进入主循环
- 修改运动或避障逻辑后,必须说明如何在实物上验证(现象、测试步骤)
- 涉及定时器、PWM 的改动,要说明对其它模块时序的影响

## 4. 目录结构(目标)

```
Keil_project/
├── main.c                  # 入口:初始化 + 主循环调度
├── App/                    # 应用层(业务逻辑)
│   └── agv.c / agv.h       # 运动状态机、避障决策
├── Drivers/                # 硬件驱动层
│   ├── motor.c / motor.h   # 电机:前进/后退/差速转向/调速
│   ├── ultrasonic.c / .h   # 超声波测距(避障)
│   ├── infrared.c / .h     # 红外避障(可选)
│   └── servo.c / servo.h   # 舵机(如需扫描避障)
├── Common/
│   ├── board_config.h      # 引脚与常量集中定义
│   └── delay.c / delay.h   # 延时函数
├── project.uvproj          # Keil 工程
├── .eide/eide.yml          # EIDE 工程
└── CLAUDE.md               # 本文件
```

## 5. 硬件假设(以实际接线为准)

- 晶振:常见为 11.0592MHz 或 12MHz;Keil 工程里当前写的 24MHz **只影响仿真**,不影响实际下载运行
- 电机驱动:L298N 双 H 桥,左右轮差速转向;ENA/ENB 接 PWM 调速
- 避障:超声波 HC-SR04(Trig 输出 / Echo 输入),可选红外避障模块
- 串口 P3.0/P3.1 保留给下载和调试,不要挪作他用
- 以下引脚为**初始建议**,实际以接线为准;修改时只改 `Common/board_config.h`:

| 功能 | 建议引脚 |
| --- | --- |
| L298N IN1 ~ IN4 | P1.0 ~ P1.3 |
| ENA / ENB(调速) | P1.4 / P1.5 |
| 超声波 Trig / Echo | P3.2 / P3.3 |
| 红外避障(左/右) | P3.4 / P3.5 |
| 舵机(可选) | P2.7 |

## 6. 工作流程

1. 动手前先读相关模块和 `Common/board_config.h`,理解现有接口
2. 保持分层:App 层不直接写 `P1 = ...` 这类寄存器操作
3. 修改完成后构建验证,确保 0 Error / 0 Warning
4. 新增模块时同步更新 `project.uvproj`、`.eide/eide.yml` 和本文件的目录结构
5. 提交前确认没有把 `Objects/`、`build/` 等构建产物加入版本库
