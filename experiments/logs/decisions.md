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
