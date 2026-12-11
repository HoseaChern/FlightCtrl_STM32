# 复现步骤

本文是命令的唯一来源. 每个阶段给出该阶段的完整命令, 产物与验收. 设计依据见 [设计文档](design.md), 实测数值见 [实验文档](experiments.md).

## 0. 环境与变量

| 项 | 值 |
| --- | --- |
| 操作系统 | Ubuntu 24.04 |
| PlatformIO Core | 6.2.0 |
| STM32 框架包 | framework-stm32cubef4 1.28.3 |
| 工具链 | toolchain-gccarmnoneeabi 1.70201.0 (GCC 7.2.1) |
| 烧录器 | J-Link |
| STM32CubeMX | `/opt/STM32CubeMX/STM32CubeMX`, `.zshrc` 别名 `stm32cubemx` |
| 调试串口 | USB-RS232 转换器, USART1, J6 DB9 |
| 仿真串口 | USB-TTL 3.3 V 转换器, USART6, J3-9/10 |
| 串口库 | pyserial 3.5 |
| Gazebo | Gazebo Harmonic |

每个 shell 会话先执行:

```bash
export PROJ="$HOME/Documents/PlatformIO_project/EmbeddedSystem_Course_2026/FlightCtrl_STM32"
export HIL_DIR="$HOME/Documents/PlatformIO_project/EmbeddedSystem_Course_2026/FlightCtrl_Gazebo"
export DEV_HIL="/dev/ttyUSB1"
export DEV_LOG="/dev/ttyUSB0"
export BAUD_HIL=921600
export BAUD_LOG=115200
cd "$PROJ"
python3 -c "import serial" 2>/dev/null || python3 -m pip install --user pyserial==3.5
git status --short
```

`DEV_HIL` 为 USART6 的 3.3 V TTL 转换器. `DEV_LOG` 为 USART1 的 USB-RS232 转换器. 每次实验前 `git status --short` 为空.

## 1. M0 工程骨架与调度

目的: 建立四任务调度, LED1 1 Hz 心跳, USART1 栈高水位输出.

当前 CubeMX 配置: FreeRTOS CMSIS_V1, `defaultTask` 128 词, 优先级 Normal, 空转不承载业务. `Task_Control`, `Task_Comm`, `Task_Status`, `Task_Log` 四个应用任务在 `USER CODE` 中创建.

执行:

```bash
mkdir -p experiments/run
pio run 2>&1 | tee experiments/run/m0_build.log
pio run -t upload
python3 tools/serial_capture.py --port "$DEV_LOG" --baud "$BAUD_LOG" --seconds 60 --out experiments/run/m0_uart.log
```

产物: `experiments/run/m0_build.log`, `experiments/run/m0_uart.log`.

验收:

1. `experiments/run/m0_build.log` 最后一行包含 `SUCCESS`.
2. LED1 (PE13) 半周期为 $0.5\ \text{s} \pm 50\ \text{ms}$.
3. `experiments/run/m0_uart.log` 每秒出现 `[M0] t=... stack(w) ctrl=.../256 comm=.../192 stat=.../128 log=.../192`, 四个剩余栈均大于分配值的 30%.

## 2. M1 通信与协议

目的: USART6 DMA 循环接收, 20 字节帧收发, 校验与丢包统计.

配置:

1. USART6 波特率 921600, 8N1, 由 CubeMX 生成.
2. DMA2 Stream1 Channel5 接收, Circular, Byte; DMA2 Stream6 Channel5 发送, Normal, Byte.
3. DMA 与 NVIC 在 `UartProtocol_Init()` 中配置, 位于 `USER CODE` 应用层, CubeMX 重新生成后保留.

执行:

```bash
mkdir -p experiments/run
pio run 2>&1 | tee experiments/run/m1_build.log
pio run -t upload
python3 tools/protocol_check.py --port "$DEV_HIL" --baud "$BAUD_HIL" --frames 2000 2>&1 | tee experiments/run/m1_protocol.log
```

产物: `experiments/run/m1_build.log`, `experiments/run/m1_protocol.log`; 代码位于 `Core/Src/app/protocol/` 与 `tools/protocol_check.py`.

验收:

1. `experiments/run/m1_build.log` 最后一行包含 `SUCCESS`.
2. `experiments/run/m1_protocol.log` 中校验错误为 0.
3. `experiments/run/m1_protocol.log` 中丢包率小于 0.1%.
4. 平均帧间隔为 $5\ \text{ms} \pm 0.5\ \text{ms}$; USB 批量上报会造成个别 10 ms 间隔, 不作为失败判据.

## 3. M2 传感器与姿态

目的: MPU6050 原始六轴读取, 互补滤波姿态输出.

CubeMX 配置: I2C1 400 kHz, PB6 SCL, PB7 SDA, 对应 J3-14 与 J3-5. PB8/PB9 为板载 24C02, 不使用.

接线:

| MPU6050 | 开发板 |
| --- | --- |
| VCC | 3.3 V |
| GND | GND |
| SCL | PB6, J3-14 |
| SDA | PB7, J3-5 |
| AD0 | GND |

执行:

```bash
mkdir -p experiments/run
pio run 2>&1 | tee experiments/run/m2_build.log
pio run -t upload
python3 tools/serial_capture.py --port "$DEV_LOG" --baud "$BAUD_LOG" --seconds 60 --out experiments/run/m2_uart.log
python3 tools/serial_capture.py --port "$DEV_LOG" --baud "$BAUD_LOG" --seconds 600 --out experiments/run/m2_static.log
```

产物: `experiments/run/m2_*`; 代码位于 `Core/Src/app/drivers/mpu6050.c` 与 `Core/Src/app/control/attitude.c`.

验收:

1. `experiments/run/m2_build.log` 最后一行包含 `SUCCESS`.
2. `experiments/run/m2_uart.log` 中 `WHO_AM_I=0x68`.
3. `experiments/run/m2_static.log` 中静止滚转与俯仰误差小于 $2^\circ$.
4. `experiments/run/m2_static.log` 中偏航漂移小于 $5^\circ/\text{min}$.
5. I2C 单次读取小于 $0.6\ \text{ms}$.

## 4. M3 控制与混控

目的: 串级 PID, X 型混控, 200 Hz PWM 输出.

执行:

```bash
mkdir -p experiments/run
pio run 2>&1 | tee experiments/run/m3_build.log
pio run -t upload
cd "$HIL_DIR"
timeout 600 gz sim -r worlds/flightctrl_hil.sdf 2>&1 | tee "$PROJ/experiments/run/m3_gazebo.log"
cd "$PROJ"
```

示波器测量 PD12-PD15, 记录到 `experiments/run/m3_pwm.txt`.

产物: `experiments/run/m3_*`; 代码位于 `Core/Src/app/control/pid.c`, `Core/Src/app/control/mixer.c`, `Core/Src/app/drivers/motor.c`.

验收:

1. `experiments/run/m3_build.log` 最后一行包含 `SUCCESS`.
2. PWM 频率为 $200\ \text{Hz} \pm 1\%$, 脉宽误差小于 $2\ \mu s$.
3. $10^\circ$ 阶跃上升时间小于 $0.2\ \text{s}$, 超调小于 20%.
4. 悬停油门为 $1606\ \mu s \pm 5\%$.

## 5. M4 故障处理

目的: IWDG 复位, RTC 备份寄存器重启计数, 通信失效保护.

执行:

```bash
mkdir -p experiments/run
pio run 2>&1 | tee experiments/run/m4_build.log
pio run -t upload
python3 tools/serial_capture.py --port "$DEV_LOG" --baud "$BAUD_LOG" --seconds 60 --out experiments/run/m4_uart.log
```

按下 SW2 后再次执行:

```bash
python3 tools/serial_capture.py --port "$DEV_LOG" --baud "$BAUD_LOG" --seconds 60 --out experiments/run/m4_uart_after.log
```

产物: `experiments/run/m4_*`; 代码位于 `Core/Src/app/status/`.

验收:

1. `experiments/run/m4_build.log` 最后一行包含 `SUCCESS`.
2. 按下 SW2 后 $1.0\ \text{s} \pm 0.1\ \text{s}$ 内复位.
3. `experiments/run/m4_uart_after.log` 中重启计数比 `experiments/run/m4_uart.log` 加一.
4. 拔掉 USART6 后 100 ms 内 LED1 切换为 2 Hz, 油门回到 1000.

## 6. M5 硬件在环与冻结

目的: Gazebo 硬件在环连续运行, 文档冻结.

执行:

```bash
mkdir -p experiments/run
pio run 2>&1 | tee experiments/run/m5_build.log
pio run -t upload
cd "$HIL_DIR"
timeout 600 gz sim -r worlds/flightctrl_hil.sdf 2>&1 | tee "$PROJ/experiments/run/m5_gazebo.log"
cd "$PROJ"
markdownlint-cli2 "**/*.md" 2>&1 | tee experiments/run/m5_markdownlint.log
```

产物: `experiments/run/m5_*`.

验收:

1. `experiments/run/m5_build.log` 最后一行包含 `SUCCESS`.
2. `experiments/run/m5_gazebo.log` 对应连续运行 10 min 无模式切换, 无 IWDG 复位.
3. 端到端延迟小于 $10\ \text{ms}$.
4. `experiments/run/m5_markdownlint.log` 中 `0 issues`.

## 7. 静态检查

```bash
clang-format --dry-run --Werror Core/Src/app/**/*.c Core/Inc/app/**/*.h
pio run -t compiledb
```

`compile_commands.json` 为生成物, 不提交.

## 8. 交付前检查

```bash
git status --short
pio run
markdownlint-cli2 "**/*.md"
```

1. `git status --short` 为空.
2. `pio run` 输出 `SUCCESS`.
3. `markdownlint-cli2` 输出 `0 issues`.
4. 当次实测值写入 [实验文档](experiments.md), 命令原始输出位于 `experiments/run/`; `experiments/logs/` 只保存人工决定保留的文件.
5. 设计参数与 `.ioc`, `platformio.ini` 一致.
6. 引脚定义与 [硬件与引脚定义](hardware.md) 一致.
