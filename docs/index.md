# 文档索引

项目状态: 冻结 (2026-12-13). 后续仅修复阻断性问题, 不再扩展功能.

## 阅读顺序

1. 读 [README](../README.md), 获取定位, 当前状态与最短自检.
2. 读本文件, 确认文档职责与当前阶段.
3. 读 [硬件与引脚定义](hardware.md), 确认板卡引脚, 电平与接线约束.
4. 读 [设计文档](design.md), 理解模型, 公式与控制律.
5. 读 [控制系统分析](control_analysis.md), 用复平面方法核对增益, 稳定性与性能指标.
6. 读 [通信协议](protocol.md), 确认帧格式与数据语义.
7. 读 [软件架构](architecture.md), 确认任务划分与资源预算.
8. 读 [复现文档](reproduction.md), 执行构建, 烧录与台架测试, 并核对阶段验收.
9. 实测后把数值写入 [实验文档](experiments.md), 命令输出写入 `experiments/run/`; `experiments/logs/` 只放人工决定保留的文件.
10. 通读 [技术报告](report/report.tex), 获取覆盖上下位机的完整论述.
11. HIL 仿真环境的架构与命令见 `FlightCtrl_Gazebo` 仓库的 `docs/`, 本仓库不复制.

## 文档职责

| 文件 | 唯一职责 | 不写什么 |
| --- | --- | --- |
| `README.md` | 顶层定位, 状态, 仓库地图 | 推导, 逐条命令, 故障排除 |
| `docs/index.md` | 阅读路径与文档约定 | 技术结论 |
| `docs/hardware.md` | 项目引脚, 接线约束, MPU6050 接线 | 控制律推导, 实测结果 |
| `docs/design.md` | 假设, 公式, 混控, 估计, 控制, 风险 | 实测数值, 可复制命令 |
| `docs/control_analysis.md` | 回路传递函数, 复平面判据, 性能指标公式与工具用法 | 实测数值, 固件参数表 |
| `docs/protocol.md` | 帧格式, 报文, 状态机, 仿真契约 | 控制律推导 |
| `docs/architecture.md` | 任务, 预算, 故障, 配置, 构建边界 | 控制律推导 |
| `docs/reproduction.md` | 命令, 阶段, 产物, 验收 | 推导, 结果统计 |
| `docs/experiments.md` | 实测值, 预测值, 判据, 偏差 | 推导, 步骤正文 |
| `docs/report/report.tex` | 覆盖上下位机的学术技术报告 | 重复实验步骤与日志全文 |
| `docs/troubleshooting.md` | 故障现象, 原因, 处理 | 新功能设计 |
| `docs/references.md` | 一手来源与访问日期 | 个人结论 |

## 单一来源约定

1. 命令只写在 `reproduction.md`, 其他文档用链接引用.
2. 实测数值只写在 `experiments.md`, 设计文档只给公式与预测.
3. 模型与控制公式写在 `design.md`, 引脚与电气定义写在 `hardware.md`, 协议定义写在 `protocol.md`, 任务与配置写在 `architecture.md`, 其他文档引用锚点.
4. 阶段判据只写在 `reproduction.md`, 实验文档按同一判据记录结果.
5. 机器相关变量 (串口设备, 烧录器, 工作目录) 集中在 `reproduction.md` 的环境一节.
6. 仿真环境的架构, 命令与 HIL 实测记录只写在 `FlightCtrl_Gazebo` 仓库, 本仓库仅在 `reproduction.md` 的 M6/M7 登记接口判据.

## 阶段与语态

文档使用一般现在时描述计划与已核实事实. 计划即复现: 执行 `reproduction.md` 中的步骤即推进对应阶段. 已完成项附命令, 文件路径或日志作为凭据.

冻结条件:

1. 全部里程碑验收通过.
2. 文档链接与锚点可达.
3. `markdownlint-cli2` 无错误.
4. 设计参数与 `.ioc`, `platformio.ini`, 代码一致.
5. 引脚定义与 `hardware.md` 及原理图一致.

## 变更控制

1. 计划偏离写入对应计划文档, 并同步更新交叉链接; `experiments/logs/decisions.md` 只记录实验主线得到的实测结论与对应处理, 字段为日期, 原计划, 改动, 原因, 影响面.
2. 每完成一个里程碑后统一修订文档, 同步目录与交叉链接.
3. 未记录的偏离不视为计划的一部分.
4. 所有 STM32 配置改动先在 `.ioc` 中完成并用 CubeMX 生成; 手写逻辑只放 `USER CODE` 区或 `Core/Src/app/`; 生成区不手工修改.
5. 交付前用 CubeMX 重新生成一次, 再执行 `pio run` 与 `markdownlint-cli2`.
