# 决策日志

本文件按时间追加, 不覆盖历史记录. 字段固定为日期, 原计划, 改动, 原因, 影响面.

## 2026-12-11 计划书重构

| 项 | 内容 |
| --- | --- |
| 原计划 | 单个 `Plan.md`, 14 字节帧, `0x01` 承载欧拉角与油门, 控制周期 10 ms, 混控直接使用臂长 $d$ |
| 改动 | 拆分为 `README.md` 与 `docs/`; 帧长 20 字节; `0x01` 原始六轴传感器, `0x02` 遥测, `0x03` 设定; 控制周期 5 ms; 混控使用 $a=d/\sqrt2$ |
| 原因 | 原方案缺少角速度输入, 内环无法运行; 仿真绕过姿态解算, 与实物不同构; 实物模式无设定值来源; 10 ms 反馈率与控制率不匹配; X 型布局力矩臂应为 $d/\sqrt2$ |
| 影响面 | 协议实现, 固件任务, 上位机插件, 里程碑判据, 实验设计 |

## 2026-12-11 构建修复

| 项 | 内容 |
| --- | --- |
| 原计划 | 未提及 `add_fpu_link_flags.py` |
| 改动 | 从 `../4_led_RTOS/` 复制脚本, `pio run` 通过 |
| 原因 | `platformio.ini` 的 `extra_scripts` 引用该文件, 缺失导致 SConscript 阶段失败 |
| 影响面 | 构建入口, 硬浮点链接参数 |

## 2026-12-11 时基优先级修正

| 项 | 内容 |
| --- | --- |
| 原计划 | TIM6 优先级必须为 0, 否则 HAL 超时失效 |
| 改动 | 保持 `.ioc` 中的优先级 15, 在文档中说明理由 |
| 原因 | 优先级 0 不可被 FreeRTOS 临界区屏蔽, 会抢占控制相关中断并增加抖动; HAL 超时允许时基被短暂屏蔽 |
| 影响面 | 设计文档 12 节, 排障文档 |

## 2026-12-11 构建依赖边界

| 项 | 内容 |
| --- | --- |
| 原计划 | PlatformIO 接管 CubeMX `Makefile`, `Drivers/` 参与构建 |
| 改动 | 明确 HAL 与启动文件来自 PlatformIO 框架包, 仓库 `Drivers/`, 根目录启动文件与链接脚本不参与 `pio run` |
| 原因 | 构建输出显示 `FrameworkHALDriver` 与 `FrameworkCMSISDevice`, `Makefile` 未被调用 |
| 影响面 | 构建流程, 依赖升级, 排障 |

## 2026-12-11 M0 四任务与调度

| 项 | 内容 |
| --- | --- |
| 原计划 | 在 CubeMX 中配置四个任务并移除 `defaultTask` |
| 改动 | `defaultTask` 保持 CubeMX 原始空转 (优先级 3, 128 词栈); 在 `USER CODE` 中创建 `Task_Control` (6, 256 词), `Task_Comm` (5, 192 词), `Task_Status` (3, 128 词), `Task_Log` (2, 192 词); `Task_Control` 每 5 ms 喂 IWDG; `Task_Log` 每秒输出栈高水位 |
| 原因 | 任务创建放在 USER CODE 可在 CubeMX 重新生成后保留; CubeMX 的 `defaultTask` 无法删除, 保持空转, 业务任务独立创建; 当前阶段需要看门狗喂狗防止 1 s 复位 |
| 验证 | `pio run` 输出 `SUCCESS`; RAM 17020 B (13.0%), Flash 16736 B (3.3%); 栈高水位见 `logs/m0/uart.log` |
| 影响面 | `Core/Src/app/app_tasks.c`, `Core/Inc/app/app_tasks.h`, `Core/Src/freertos.c` USER CODE, `Core/Inc/FreeRTOSConfig.h` USER CODE |

## 2026-12-11 原理图核对

| 项 | 内容 |
| --- | --- |
| 原计划 | I2C1 使用 PB6/PB7; USART1 视为普通 TTL; 未记录板载外设占用 |
| 改动 | 新增 `docs/hardware.md`; 记录完整引脚, J3/J10 接插件, 板载外设与电平; 标注 I2C1 两套接法 |
| 原因 | 原理图显示板载 I2C1 为 PB8/PB9 并接 24C02, PB6 为 CAN2_TX, PB7 为 DCMI_VSYNC; USART1 经 SP3232 为 RS232 电平 |
| 影响面 | M0 台架接线, M2 传感器接线, `.ioc` 是否修改, 串口工具选择 |

## 2026-12-11 I2C1 方案确认

| 项 | 内容 |
| --- | --- |
| 原计划 | 方案 A/B 并列, 暂不修改 `.ioc` |
| 改动 | 采用方案 A: `.ioc` 将 I2C1 从 PB6/PB7 改为 PB8/PB9, `Core/Src/i2c.c` 同步修改 |
| 原因 | 原理图板载 I2C1 为 PB8/PB9, 带 4.7 kΩ 上拉, 不占用 CAN2 与 DCMI; PB6/PB7 无板载上拉 |
| 影响面 | MPU6050 必须从 U2 的 5/6 脚引出 SDA/SCL; 不可再使用 J3-14/J3-5 接传感器; 构建通过, Flash 变为 13100 B |
| 验证 | `pio run` 输出 `SUCCESS`; CubeMX 为系统级安装 (`/opt/STM32CubeMX/STM32CubeMX`, `.zshrc` 别名 `stm32cubemx`), 已在 GUI 中重新生成, `.ioc` 与 `Core/Src/i2c.c` 均为 PB8/PB9 |

## 2026-12-11 M2 传感器与姿态

| 项 | 内容 |
| --- | --- |
| 原计划 | MPU6050 接 PB8/PB9, 静态姿态误差小于 2°, 偏航漂移小于 5°/min |
| 改动 | 改用 J3-14 PB6 SCL 与 J3-5 PB7 SDA; 实现 MPU6050 读取与互补滤波; 增加陀螺零偏标定 |
| 原因 | PB8/PB9 固定连接板载 24C02, 不引出; PB6/PB7 在 J3 可用, 但需禁用 CAN2/DCMI 并使用模块上拉 |
| 影响面 | 滚转/俯仰标准差约 0.03°, 通过; 偏航漂移约 -7.5°/s, 未通过; 需检查 z 轴零偏或确认静置 |

## 2026-12-12 M3 串口映射

| 项 | 内容 |
| --- | --- |
| 原计划 | 按 `DEV_LOG=/dev/ttyUSB0`, `DEV_HIL=/dev/ttyUSB1` 固定编号选择串口 |
| 改动 | 增加 `tools/serial_ports.py`, 按 USB VID:PID 解析: `0403:6001` (FTDI FT232R) 为 `DEV_LOG`, `10c4:ea60` (CP210x) 为 `DEV_HIL`; 复现文档用该命令计算设备路径 |
| 原因 | 重新插拔后 `ttyUSB0` 与 `ttyUSB1` 顺序颠倒; USB VID:PID 不随枚举顺序变化 |
| 影响面 | `tools/serial_ports.py`, `docs/reproduction.md` 第 0 节, M3 采集与协议检查命令 |

## 2026-12-12 M3 断线自检与标定判据

| 项 | 内容 |
| --- | --- |
| 原计划 | 断线后复位或上电即得到 `0x58`; 复位或断电均可验证 `bz` |
| 改动 | 断线自检改为断电后拔掉四根线再上电; 标定持久化改用 RESET 键 |
| 原因 | 上电后再拔线只置 bit3, 得到 `0x08`; 上电前断线才置 bit4 与 bit6, 得到 `0x58`; 断电丢失备份域, 断电后的 `bz` 来自重新标定 |
| 影响面 | `docs/reproduction.md` 第 4.1.3 与 4.1.4 节, `docs/experiments.md` M3 行 |

## 2026-12-12 M3 按键时间戳

| 项 | 内容 |
| --- | --- |
| 原计划 | 按键事件在 `Task_Log` 输出时取 RTC 时间戳, `Task_Status` 只负责入队 |
| 改动 | `Task_Status` 在消抖确认时读取 RTC 日期时间字段并入队, `Task_Log` 负责格式化; 固件版本 0.3.0 -> 0.3.3 |
| 原因 | `Task_Log` 周期 1 s, 同一秒内入队的按下与抬起共用同一时间戳; 若在 `Task_Status` 内调用 `snprintf`, 其 512 B 栈会溢出并触发 IWDG 复位, 故只入队整型字段 |
| 影响面 | `Core/Src/app/app_tasks.c`, `Core/Inc/app/app_config.h`, 固件 RAM 19088 B 与 Flash 34176 B, M3 按键日志 |

## 2026-12-12 M4 姿态反解符号

| 项 | 内容 |
| --- | --- |
| 原计划 | 滚转与俯仰使用 `atan2(f_y,f_z)` 与 `atan2(-f_x,sqrt(f_y^2+f_z^2))` |
| 改动 | 改为 $\phi=\operatorname{atan2}(-f_y,-f_z)$ 与 $\theta=\operatorname{atan2}(f_x,\sqrt{f_y^2+f_z^2})$ |
| 原因 | 机体系为 FRD, 静止时 $f_z\approx-8192$ LSB; 旧式在水平时滚转分支为 $\pi$, 与 Gazebo 传感器契约不符 |
| 影响面 | `Core/Src/app/control/attitude.c`, M2 绝对角约定, M4 滚转/俯仰控制方向 |

## 2026-12-12 M4 混控偏航臂

| 项 | 内容 |
| --- | --- |
| 原计划 | 偏航力矩取 $\tau_z=\sum\sigma_i cT_i$, 分配矩阵使用 $c$ |
| 改动 | 定义 $q=c/k_T=0.01\ \text{m}$, 改为 $\tau_z=\sum\sigma_i qT_i$; 矩阵, 逆矩阵与 `mixer.c` 同步替换 |
| 原因 | $c$ 的单位为 $\text{N}\cdot\text{m}/\mu s^2$, 直接乘推力 $T_i$ 量纲不成立; 主机测试中偏航力矩无法回算并立即饱和 |
| 影响面 | `docs/design.md` 第 6 节, `Core/Src/app/control/mixer.c`, `Core/Inc/app/control/mixer.h`, 偏航权限 |

## 2026-12-12 M4 电机位置表

| 项 | 内容 |
| --- | --- |
| 原计划 | M1 $(a,-a)$ 前右, M2 $(-a,-a)$ 后右, M3 $(-a,a)$ 后左, M4 $(a,a)$ 前左 |
| 改动 | 改为 M1 $(a,a)$ 前右, M2 $(-a,a)$ 后右, M3 $(-a,-a)$ 后左, M4 $(a,-a)$ 前左 |
| 原因 | FRD 的 $y$ 轴向右; 旧表把 $y$ 正方向当作向左, 与混控矩阵 $\tau_x$ 行符号矛盾 |
| 影响面 | `docs/design.md` 第 6 节, 电机接线与滚转/俯仰力矩方向 |

## 2026-12-12 M4 飞行状态与 FSM

| 项 | 内容 |
| --- | --- |
| 原计划 | 仅 DISARMED/TAKEOFF/HOVER/LAND/FAILSAFE 五态, `cmd` 0-5 |
| 改动 | 增加 FORWARD, BACKWARD, TURN_LEFT_FORWARD, TURN_RIGHT_FORWARD, MANUAL; `cmd` 6-9; 状态转移表与函数指针表实现 |
| 原因 | 四旋翼需要前进, 后退与转向前进; 六轴 IMU 偏航漂移使转向只能作为相对转向, 精度较低 |
| 影响面 | `docs/design.md` 第 8.1 节, `docs/protocol.md` `cmd`/`state`, `Core/Src/app/control/flight_fsm.c` |

## 2026-12-12 M5 保护项扩展

| 项 | 内容 |
| --- | --- |
| 原计划 | 仅 IWDG 复位, 重启计数, 设定超时与启动横幅 |
| 改动 | 增加 IMU I2C 断连, 任务失活, 控制周期超时, UART 通信错误, 时钟/RTC/IWDG/PWM 启动自检与故障清除后的解除条件 |
| 原因 | 原计划遗漏运行中 IMU 断连; 任务与执行器链路缺少失活检测; 通信错误只计数而未进入安全状态; 启动横幅未区分各外设自检结果 |
| 影响面 | `Core/Src/app/app_tasks.c`, `docs/architecture.md` 第 5 节, `docs/protocol.md` flags bit5/bit7, `docs/reproduction.md` 第 6 节 |
