# 路线图

本文件定义里程碑, 步骤与验收判据. 命令正文见 [复现文档](reproduction.md), 实测记录见 [实验文档](experiments.md).

## 当前进度

| 里程碑 | 状态 | 说明 |
| --- | --- | --- |
| M0 | 代码完成, 待硬件验收 | 四任务已实现, LED 与栈高水位待上板验证 |
| M1 | 未开始 | 协议与 DMA 未实现 |
| M2 | 未开始 | 传感器与姿态估计未实现 |
| M3 | 未开始 | 控制与混控未实现 |
| M4 | 未开始 | 看门狗复位链路未验证 |
| M5 | 未开始 | 上位机与文档冻结未完成 |

## M0 工程骨架与调度(预计 0.5 天)

目标: 下位机能够编译, 烧录, 启动 FreeRTOS 四任务, 并以 1 Hz 翻转 LED1.

步骤:

1. 按 [硬件与引脚定义](hardware.md#2-接线约束) 核对 I2C1, USART1, USART6, TIM4 与 LED/按键的接线和电平.
2. 保留 CubeMX 生成的 `defaultTask` 作为 `Task_Status`, 在 `freertos.c` 的 USER CODE 区创建 `Task_Control`, `Task_Comm`, `Task_Log`.
3. 在 `Core/Src/app/` 建立应用层目录, 由生成的任务入口调用应用层函数.
4. 实现 `Task_Status` 的 LED1 翻转与 `Task_Control` 的 5 ms 周期空转.
5. 在每个任务中记录栈高水位, 通过 USART1 每秒打印一次.

产物: `Core/Src/app/`, 四个任务入口, 启动日志.

验收:

1. `pio run` 输出 `SUCCESS`.
2. 示波器测 PE13 半周期 $0.5\ \text{s} \pm 50\ \text{ms}$. LED1 为低电平点亮, 初始高电平为灭.
3. USART1 日志显示四个任务栈高水位均大于 30%.
4. 连续运行 1 小时无 HardFault.

注意: CubeMX 生成的 `defaultTask` 无法删除, 复用为 `Task_Status`, 不创建第五个任务. 其余三个任务在 `USER CODE` 中创建, 保证 CubeMX 重新生成后仍保留.

## M1 通信与协议(预计 1 天)

目标: USART6 以 DMA 循环接收加 IDLE 中断工作, 完成 20 字节帧的收发, 校验与丢包统计.

步骤:

1. 在 CubeMX 中为 USART6 配置接收与发送 DMA, 优先级按 [软件架构 6 节](architecture.md#6-cubemx-配置原则).
2. 在 `Core/Src/app/protocol/` 实现帧结构, 状态机, 校验与计数.
3. 实现 `Task_Comm` 的环形缓冲排空与快照更新.
4. 编写 `tools/protocol_check.py`, 按 200 Hz 发送 `0x03` 并接收 `0x02`, 统计校验错误与丢包.
5. 在 `Task_Control` 中按 200 Hz 发送 `0x02` 遥测.

产物: `Core/Src/app/protocol/`, `tools/protocol_check.py`.

验收:

1. [复现文档 7.2 节](reproduction.md#72-usart6-协议回环) 的脚本发送 2000 帧, 校验错误为 0.
2. 丢包率小于 0.1%.
3. 帧间隔 $5\ \text{ms} \pm 0.5\ \text{ms}$.
4. 人为拔掉发送线 200 ms 后, 丢包计数增加且不误判为有效帧.

注意: 921600 bps 下不得使用逐字节接收中断. DMA 环形缓冲容量按最长 100 ms 数据量设计, 即不小于 1200 字节.

## M2 传感器与姿态估计(预计 1 天)

目标: 完成 MPU6050 初始化, 原始数据读取, 量程换算与互补滤波, 仿真与实物走同一路径.

前置: 已确认 I2C1 采用 [硬件与引脚定义](hardware.md#3-mpu6050-接线) 的方案 A (PB8/PB9). 接线前从 U2 的 5/6 脚引出 SDA/SCL, 并与板载 24C02 共用 3.3 V 与 GND.

步骤:

1. 在 `Core/Src/app/drivers/mpu6050.c` 实现寄存器配置与 14 字节突发读取, 寄存器值按 [通信协议 5 节](protocol.md#5-仿真传感器的生成契约).
2. 实现原始值到国际单位的换算与静止零偏标定.
3. 在 `Core/Src/app/control/attitude.c` 实现 [设计文档 7 节](design.md#7-姿态估计) 的互补滤波.
4. 在 `Task_Control` 中按仿真模式选择 I2C 或 `0x01` 快照.
5. 静态采集 10 分钟原始数据, 计算角度噪声与偏航漂移.

产物: `Core/Src/app/drivers/mpu6050.c`, `Core/Src/app/control/attitude.c`, 静态数据日志.

验收:

1. `WHO_AM_I` 读回 `0x68`.
2. 静止时滚转与俯仰误差小于 $2^\circ$.
3. 偏航漂移小于 $5^\circ/\text{min}$.
4. I2C 单次读取耗时小于 $0.6\ \text{ms}$.
5. 仿真模式与实物模式在相同输入下姿态输出差值小于 $2^\circ$.
6. 3.3 V 供电在 3.2-3.4 V 之间, I2C 上拉电阻与所选方案一致.

注意: 偏航无绝对参考, 验收只测漂移率, 不测绝对航向.

## M3 控制与混控(预计 2 天)

目标: 完成串级 PID, X 型混控, 饱和处理与 PWM 输出, 在 Gazebo 中实现稳定悬停与姿态阶跃.

步骤:

1. 在 `Core/Src/app/control/pid.c` 实现 [设计文档 8 节](design.md#8-串级-pid) 的外环与内环, 含抗饱和与偏航回绕.
2. 在 `Core/Src/app/control/mixer.c` 按 [设计文档 6 节](design.md#6-x-型混控) 展开分配律, 实现逐电机钳位与饱和标志.
3. 在 `Core/Src/app/drivers/motor.c` 实现微秒到 TIM4 CCR 的映射.
4. 台架测量 PWM 频率, 脉宽与四通道一致性. 四路输出为 PD12-PD15, 对应 J10-11/10/9/8.
5. 接入上位机, 先单轴阶跃, 再三轴联调, 最后悬停.

产物: `Core/Src/app/control/pid.c`, `Core/Src/app/control/mixer.c`, `Core/Src/app/drivers/motor.c`.

验收:

1. PWM 频率 $200\ \text{Hz} \pm 1\%$, 脉宽误差小于 $2\ \mu s$.
2. 滚转与俯仰阶跃 $10^\circ$: 上升时间小于 $0.2\ \text{s}$, 超调小于 20%, 稳态误差小于 $1^\circ$.
3. 偏航阶跃 $20^\circ$: 稳态误差小于 $5^\circ$, 无持续振荡.
4. 悬停油门落在 $1606\ \mu s \pm 5\%$.
5. 饱和标志在力矩需求超过限幅时置位, 退出后自动清零.

注意: 先调内环再调外环, 一次只改一个增益. 阶跃实验必须记录控制任务耗时.

## M4 故障处理与鲁棒性(预计 1 天)

目标: 验证看门狗复位, 重启计数, 通信超时指示与失效保护.

步骤:

1. 实现 SW2 EXTI 回调, 置 `wdg_pause` 标志.
2. 在 `Task_Control` 中检测标志并停止喂狗.
3. 实现 RTC 备份寄存器重启计数与 USART1 打印.
4. 实现设定帧与传感器帧超时判定, LED 切换与失效保护.
5. 依次注入故障: 拔串口, 暂停喂狗, 断电重启.

产物: `Core/Src/app/status/` 与故障日志.

验收:

1. 按下 SW2 后 $1.0\ \text{s} \pm 0.1\ \text{s}$ 内复位.
2. 复位后 USART1 打印的重启计数加一.
3. 拔掉 USART6 后 100 ms 内 LED1 切换为 2 Hz, 油门回到 1000.
4. 恢复通信后 100 ms 内回到正常模式.

注意: IWDG 启动早于调度器, 启动流程必须小于 1 s. 若新增启动延时, 先调整 IWDG 超时并记录原因.

## M5 硬件在环联调与文档冻结(预计 2 天)

目标: 上位机插件与下位机连续运行 10 分钟, 完成数据归档与文档冻结.

步骤:

1. 按 [复现文档 8 节](reproduction.md#8-gazebo-硬件在环) 编译并启动 Gazebo 插件.
2. 记录悬停, 阶跃, 抗扰动三组实验的原始日志.
3. 把实测值与预测值写入 [实验文档](experiments.md), 偏差写入决策日志.
4. 执行 [复现文档 11 节](reproduction.md#11-交付前检查) 的全部检查.
5. 打 annotated tag, 冻结文档.

产物: `experiments/logs/` 归档, 更新后的实验文档, 冻结 tag.

验收:

1. 连续运行 10 分钟无模式切换, 无看门狗复位.
2. 端到端延迟小于 $10\ \text{ms}$.
3. 全部里程碑判据通过.
4. `markdownlint-cli2 "**/*.md"` 输出 `0 issues`.

注意: 冻结后只允许在决策日志中追加偏离, 不再直接修改设计参数.
