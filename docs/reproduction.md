# 复现文档

本文件是命令与操作步骤的唯一来源. 设计参数见 [设计文档](design.md), 引脚与电平见 [硬件与引脚定义](hardware.md), 实测结果见 [实验文档](experiments.md).

## 1. 环境

| 项 | 版本或取值 | 说明 |
| --- | --- | --- |
| 操作系统 | Ubuntu 24.04 | 当前开发机 |
| PlatformIO Core | 6.2.0 | `pio --version` |
| STM32 框架包 | framework-stm32cubef4 1.28.3 | 由 PlatformIO 管理 |
| 工具链 | toolchain-gccarmnoneeabi 1.70201.0 (GCC 7.2.1) | 由 PlatformIO 管理 |
| 烧录器 | J-Link | `upload_protocol = jlink` |
| STM32CubeMX | 系统级安装 | `/opt/STM32CubeMX/STM32CubeMX`, `.zshrc` 别名 `stm32cubemx` |
| 调试串口 | USB-RS232 转换器 | 接 J6 DB9, USART1 为 RS232 电平 |
| 仿真串口 | USB-TTL 3.3 V 转换器 | 接 J3-9/10, USART6 为 3.3 V TTL |
| 串口工具 | PlatformIO monitor 或 picocom | `pio device monitor` |
| 文档检查 | markdownlint-cli2 0.24.2 | 全局 npm 包 |
| 仿真器 | Gazebo Harmonic | 上位机侧, 当前仓库未包含 |

机器相关变量集中在下一节. 换机只改这一处.

## 2. 机器相关变量

```bash
export PROJ="$HOME/Documents/PlatformIO_project/EmbeddedSystem_Course_2026/FlightCtrl_STM32"
export DEV_HIL="/dev/ttyUSB0"      # USART6, 3.3 V TTL, 921600 bps
export DEV_LOG="/dev/ttyUSB1"      # USART1, RS232, 115200 bps
export BAUD_HIL=921600
export BAUD_LOG=115200
cd "$PROJ"
```

`DEV_HIL` 使用 USB-TTL 转换器接 J3-9/10. `DEV_LOG` 使用 USB-RS232 转换器接 J6 DB9 的 2/3/5 脚. 两者不可混用, RS232 电平直接接 J3 会损坏 MCU. 若使用 J-Link 虚拟串口, 用 `pio device list` 确认实际设备名后替换.

## 3. 版本控制基线

执行任何调试改动前, 确认工作区干净:

```bash
git status --short
```

预期输出为空. 若不为空, 先提交或暂存, 保证每次实验可回退.

## 4. 构建

```bash
pio run
```

预期最后一行包含:

```text
========================= [SUCCESS] =========================
```

当前基线产物:

```text
RAM:   12.8% (used 16760 bytes from 131072 bytes)
Flash:  2.5% (used 13096 bytes from 514288 bytes)
```

RAM 与 Flash 数值随代码变化, 以当次输出为准, 记录到 [实验文档](experiments.md).

生成 clangd 编译数据库:

```bash
pio run -t compiledb
```

产物为 `compile_commands.json`. 该文件为生成物, 不提交.

## 5. 烧录

```bash
pio run -t upload
```

预期输出 `SUCCESS`. 烧录后按复位键, LED1 应进入 1 Hz 闪烁 (M0 完成后).

## 6. 串口权限与接线

首次使用需把当前用户加入 `dialout` 组:

```bash
sudo usermod -aG dialout "$USER"
```

重新登录后生效. 检查设备:

```bash
pio device list
```

接线:

| 链路 | 开发板 | 转换器 | 电平 |
| --- | --- | --- | --- |
| USART1 | J6 DB9-2 | RX | RS232 |
| USART1 | J6 DB9-3 | TX | RS232 |
| USART1 | J6 DB9-5 | GND | - |
| USART6 | J3-9 PC6 TX | RX | 3.3 V TTL |
| USART6 | J3-10 PC7 RX | TX | 3.3 V TTL |
| USART6 | J3-2 GND | GND | - |

## 7. 台架测试

### 7.1 LED 与调度

操作: 烧录 M0 固件, 复位.

判据: LED1 半周期 $0.5\ \text{s} \pm 50\ \text{ms}$. 用示波器测 PE13, 或录制 10 个周期取平均.

同时通过 USART1 观察每秒日志:

```text
[M0] t=...s stack(w) ctrl=.../256 comm=.../192 stat=.../128 log=.../192
```

四个任务的剩余栈均需大于分配值的 30%.

### 7.2 USART6 协议回环

操作: 上位机脚本按 [通信协议 1 节](protocol.md#1-帧格式) 发送 2000 帧 `0x03`, 同时接收 `0x02`.

```bash
python3 tools/protocol_check.py --port "$DEV_HIL" --baud "$BAUD_HIL" --frames 2000
```

该脚本当前未实现, 属于 M1 产物. 预期:

1. 校验错误 0 帧.
2. 丢包率小于 0.1%.
3. 帧间隔 $5\ \text{ms} \pm 0.5\ \text{ms}$.

### 7.3 MPU6050 识别

操作: 按 [硬件与引脚定义](hardware.md#3-mpu6050-接线) 接线: SCL 接 PB8 (U2-6), SDA 接 PB9 (U2-5), 与板载 24C02 共用 I2C1. 当前 `.ioc` 已配置 PB8/PB9.

实物模式上电, 通过 USART1 查看启动日志.

```bash
pio device monitor --port "$DEV_LOG" --baud "$BAUD_LOG"
```

判据: 日志包含 `WHO_AM_I=0x68`, 且连续 100 次读取无 NACK.

### 7.4 PWM 输出

操作: 将 PD12-PD15 接示波器, 依次输出 1000, 1500, 2000 微秒.

判据:

1. 频率 $200\ \text{Hz} \pm 1\%$.
2. 脉宽误差小于 $2\ \mu s$.
3. 四通道相位一致, 无互补重叠.

### 7.5 控制任务耗时

操作: 在 `Task_Control` 入口置高 GPIO, 出口置低, 用示波器测脉宽.

判据: 脉宽小于 $1\ \text{ms}$, 周期抖动小于 $100\ \mu s$.

## 8. Gazebo 硬件在环

上位机代码不在本仓库. 本节定义接口与预期启动顺序, 具体路径以上位机仓库为准.

1. 安装 Gazebo Harmonic 与开发头文件.
2. 编译上位机 Gazebo 系统插件, 产物为共享库.
3. 启动世界文件, 加载四旋翼模型与插件.
4. 插件打开 `$DEV_HIL`, 以 200 Hz 交换 `0x01`, `0x02`, `0x03` 帧.
5. 下位机进入仿真模式, `0x02` 的 `mode` 字段应为 1.

验收:

1. 悬停油门落在 $1606\ \mu s \pm 5\%$.
2. 姿态阶跃 $10^\circ$ 的上升时间小于 $0.2\ \text{s}$, 超调小于 20%.
3. 端到端延迟小于 $10\ \text{ms}$.
4. 连续运行 10 分钟无丢帧导致的模式切换.

## 9. CubeMX 修改与再生成

修改 `.ioc` 前先提交当前状态. 生成后检查 `git diff`, 只接受目标外设的变化.

1. 启动 CubeMX: `stm32cubemx` 或 `/opt/STM32CubeMX/STM32CubeMX`, 打开 `FlightCtrl_STM32.ioc`.
2. 核对时钟树: HSE 8 MHz, PLLM=4, PLLN=168, PLLP=2, PLLQ=4. 数值依据见 [软件架构 6 节](architecture.md#6-cubemx-配置原则).
3. 在 USART6 的 DMA Settings 增加接收与发送请求, 方向与外设到内存设置按 [软件架构 6 节](architecture.md#6-cubemx-配置原则) 第 7 条.
4. 在 NVIC 中使能 USART6 全局中断与对应 DMA 流中断, 优先级按第 8 条.
5. 确认 SYS 的 Timebase Source 为 TIM6, TIM6 中断优先级为 15.
6. 确认 IWDG 预分频 32, 重装值 999.
7. 确认 RTC 使用 LSE, 异步预分频 127, 同步预分频 255.
8. 确认 I2C1 引脚为 PB8/PB9, 与 [硬件与引脚定义](hardware.md#2-接线约束) 的方案 A 一致.
9. 在 FreeRTOS 中建立四个任务, 栈与优先级按 [软件架构 1 节](architecture.md#1-任务划分).
10. 在 Project Manager 勾选 `Keep User Code when re-generating` 与按外设生成 `.c/.h` 对.
11. 点击 `GENERATE CODE`, 等待生成完成.
12. 执行 `pio run`, 确认 `SUCCESS`.

注意:

1. CubeMX 会重写 `Core/Src/main.c`, `Core/Src/freertos.c` 与 `Core/Src/stm32f4xx_it.c` 中非 USER CODE 区域. 应用代码放在 `Core/Src/app/` 与 `Core/Inc/app/`, 避免被覆盖.
2. 重新生成后 `Drivers/` 会更新, 但 PlatformIO 实际使用框架包 HAL. 版本差异按 [软件架构 7 节](architecture.md#7-构建与依赖边界) 处理.
3. 修改 `.ioc` 与生成代码应在同一次提交中完成, 避免配置与源码不一致.

## 10. 静态检查

C 代码格式检查, 对应用层源文件执行:

```bash
clang-format --dry-run --Werror Core/Src/app/**/*.c Core/Inc/app/**/*.h
```

当前无应用层文件, 该命令在 M1 后生效.

Markdown 检查:

```bash
markdownlint-cli2 "**/*.md"
```

预期输出 `0 issues`.

## 11. 交付前检查

1. `git status --short` 为空.
2. `pio run` 输出 `SUCCESS`.
3. `markdownlint-cli2 "**/*.md"` 输出 `0 issues`.
4. 当次实测值已写入 [实验文档](experiments.md), 原始日志已归档到 `experiments/logs/`.
5. 设计参数与 `.ioc`, `platformio.ini` 一致.
6. 引脚定义与 [硬件与引脚定义](hardware.md) 一致, 包括 I2C 方案, LED 极性, 串口电平.
