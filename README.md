# FlightCtrl_STM32

[English](README.en.md)

以 STM32F407VET6 为核心的四旋翼飞控固件. 固件独立运行完整控制链: MPU6050 原始数据读取, 姿态估计, 串级 PID, X 型混控与四路 PWM 输出, 以及看门狗与失效保护.

**项目状态**: 冻结 (2026-12-13). 功能与文档不再扩展; 后续仅修复阻断性问题. 冻结时已知偏差: M4 滚转阶跃超调 46.1%, 未达到 20% 内部判据; M7 600 s HIL 已通过.

**项目定位**: 本仓库即飞控本体, 可独立构建, 烧录与实飞. 实飞时传感器来自 MPU6050, 执行器为电调; 仿真时由 `FlightCtrl_Gazebo` 仓库提供 Gazebo 物理模型与 IMU 原始数据, 固件代码不变, 只替换传感器来源与执行器作用点.

## 两个仓库的角色

| 仓库 | 职责 |
| --- | --- |
| `FlightCtrl_STM32` (本仓库) | 四旋翼飞控固件, 全部控制律与故障处理. |
| `FlightCtrl_Gazebo` | 无实体条件下的仿真环境, 只提供被控对象与传感器, 不参与控制. |

两个仓库各自独立 Git 管理, 可以独立推送到远端. 二者只通过 USART6 的 20 字节定长帧耦合, 协议定义见 [通信协议](docs/protocol.md).

本地联调时两个仓库放在同一父目录, 即 `../FlightCtrl_Gazebo`; 这一目录关系只用于 HIL 运行, 不进入文档正文与构建脚本.

## 目标与非目标

目标:

1. 建立 STM32F407 + FreeRTOS 的 200 Hz 姿态控制闭环.
2. 以 MPU6050 原始六轴数据为唯一传感器输入, 仿真与实物同构.
3. 用 Gazebo Harmonic 验证混控矩阵, 推力模型与姿态响应.
4. 实现看门狗, 通信超时与重启计数三项故障处理.

非目标:

1. 位置控制, 自主航线与避障.
2. 磁力计定航, 绝对偏航保持.
3. 遥控接收机与地面站协议栈.
4. 机械结构与气动参数辨识.

详细边界见 [设计文档](docs/design.md).

## 当前状态

| 阶段 | 状态 | 依据 |
| --- | --- | --- |
| CubeMX 外设骨架 | 已完成 | `FlightCtrl_STM32.ioc`, `Core/` |
| PlatformIO 构建 | 已完成 | `pio run` 输出 `SUCCESS` |
| 应用层任务 (M0) | 已完成 | 四任务与 LED 心跳, 见 `experiments/logs/m0/uart.log` |
| 通信协议 (M1) | 已完成 | 2000 帧 0 校验错误, 见 [实验文档](docs/experiments.md) |
| 姿态估计 (M2) | 已完成 | 600 s 静置滚转/俯仰标准差 0.163°/0.022°; 偏航仅记录 |
| 基础运行功能 (M3) | 已完成 | 固件 0.3.3 重做: 计数器, RTC 持久化, 按键, 自检 `0x58`/`0x00`, 5 s 汇总, `0x04` 100 ms |
| 控制与混控 (M4) | 已完成 (有已知偏差) | 函数指针 FSM, PID, 混控与电机映射; HIL 起飞, 悬停, 速度跟踪, 地面与高台降落通过; 阶跃超调 46.1% 超过 20% 判据, 冻结时保留 |
| 故障处理 (M5) | 已完成 | SW2 停狗, 重启计数, 任务失活, 控制超时, 通信错误与启动自检已实现并台架验证 |
| HIL 框架构建 (M6) | 已完成 | 框架位于 `FlightCtrl_Gazebo` 仓库, 构建, 世界加载与桥接自检通过 |
| 硬件在环与冻结 (M7) | 已完成 | 位姿/速度接口, 速度跟踪, 地面与高台起降已验证; 600 s 连续悬停高度 0.80-0.82 m, 延迟 0.02-0.04 ms, 无 FAILSAFE; 结果见 `FlightCtrl_Gazebo` 仓库 `docs/experiments.md` |

阶段与验收见 [复现文档](docs/reproduction.md).

## 功能主线

1. 四任务调度: 控制 5 ms, 通信 1 ms, 状态 50 ms, 日志 1 s; 慢循环 100 ms 与 5 s 汇总由分频得到.
2. 传感器与估计: MPU6050 原始六轴读取, 互补滤波滚转/俯仰, 陀螺积分偏航.
3. 控制: 姿态角环, 角速度 PI(D), 速度/高度外环, X 型混控, 200 Hz PWM.
4. 状态机: DISARMED, TAKEOFF, HOVER, MANUAL, LAND, FAILSAFE, 以及仅用于调试验证的 FORWARD, BACKWARD, TURN_LEFT_FORWARD, TURN_RIGHT_FORWARD 四个方向状态; MANUAL 是实际控制核心并唯一读取 `dir_north`, `dir_east`, `speed_cms`, `dir_up`, `speed_v_cms` 速度字段, 设定超时 100 ms.
5. 基础运行: 0-9999 计数器, RTC 时间与重启计数, 三路按键, LED 心跳, USART1 时间戳日志.
6. 协议: USART6 20 字节帧, 五态接收解析状态机采用函数指针表分派; 0x03 指令, 0x01/0x05/0x06 传感器, 0x02/0x04 遥测与状态.

## 工具栏

| 工具 | 用途 | 使用或调用方 |
| --- | --- | --- |
| `tools/serial_ports.py` | 按 VID:PID 解析 USART1/6 适配器 | `python3 tools/serial_ports.py hil`; 复现命令与 Gazebo launch 使用 |
| `tools/serial_capture.py` | 采集 USART1 ASCII 日志并按前缀过滤 | `--port/--baud/--seconds/--out`; M2/M3/M7 复现步骤 |
| `tools/protocol_check.py` | 注入 0x03 并统计 0x02/0x04 的丢帧, 间隔, 校验错误 | M1/M3/M5 验收, 见复现文档 |
| `tools/control_analysis.py` | 连续域回路分析, 零极点/根轨迹/Bode/阶跃指标 | 见 [控制分析](docs/control_analysis.md) |
| `tests/host/test_m4.c` | 主机侧混控, PID 与 FSM 单元测试 | `docs/reproduction.md` 第 5 节 |
| `add_fpu_link_flags.py` | 为 PlatformIO 注入硬浮点链接参数 | `platformio.ini` 的 extra_scripts |

## 快速自检

在工作区根目录执行:

```bash
pio run
```

预期最后一行包含 `SUCCESS`. 完整构建, 烧录与台架测试步骤见 [复现文档](docs/reproduction.md).

## 仓库地图

```text
FlightCtrl_STM32/
├── Core/
│   ├── Inc/                 # CubeMX 生成头文件
│   └── Src/                 # CubeMX 生成源码, main.c, freertos.c
├── Drivers/                 # STM32F4 HAL 与 CMSIS, CubeMX 导出备份
├── Middlewares/             # FreeRTOS 源码
├── docs/                    # 硬件, 设计, 协议, 架构, 复现, 实验, 排障与参考
├── experiments/logs/        # 只读实验归档
├── tools/                   # 串口采集, 协议检查, 串口识别与控制分析
├── FlightCtrl_STM32.ioc     # CubeMX 工程配置
├── platformio.ini           # PlatformIO 构建入口
├── add_fpu_link_flags.py    # 硬浮点链接参数
└── Makefile                 # CubeMX 导出, 当前不作为构建入口
```

## 文档索引

| 文档 | 回答的问题 |
| --- | --- |
| [docs/index.md](docs/index.md) | 阅读顺序与文档约定 |
| [docs/hardware.md](docs/hardware.md) | 板卡电源, 引脚定义, 接插件与硬件冲突 |
| [docs/design.md](docs/design.md) | 模型, 公式, 混控, 估计, 控制与风险 |
| [docs/control_analysis.md](docs/control_analysis.md) | 回路传递函数, 复平面判据, 性能指标与调参用法 |
| [docs/protocol.md](docs/protocol.md) | 帧格式, 报文类型, 状态机与仿真契约 |
| [docs/architecture.md](docs/architecture.md) | 任务, 预算, 故障处理与构建边界 |
| [docs/reproduction.md](docs/reproduction.md) | 命令, 阶段与验收 |
| [docs/experiments.md](docs/experiments.md) | 实测值, 预测值与偏差 |
| [docs/report/report.tex](docs/report/report.tex) | 覆盖上下位机的技术报告 (XeLaTeX) |
| [docs/troubleshooting.md](docs/troubleshooting.md) | 故障现象与诊断 |
| [docs/references.md](docs/references.md) | 一手来源与访问日期 |

仿真环境的架构与命令见 `FlightCtrl_Gazebo` 仓库的 `docs/`.

## 许可证

Apache License 2.0, 见 [LICENSE](LICENSE).
