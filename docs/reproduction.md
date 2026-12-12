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
| J-Link 命令行工具 | `$HOME/.platformio/packages/tool-jlink/JLinkExe`, 环境变量 `JLINK` |
| STM32CubeMX | `/opt/STM32CubeMX/STM32CubeMX`, `.zshrc` 别名 `stm32cubemx` |
| 调试串口 | USB-RS232 转换器, USART1, J6 DB9 |
| 仿真串口 | USB-TTL 3.3 V 转换器, USART6, J3-9/10 |
| 串口识别 | `tools/serial_ports.py`, 按 USB VID:PID 选择 |
| 串口库 | pyserial 3.5 |
| Gazebo | Gazebo Harmonic |

每个 shell 会话先执行:

```bash
export PROJ="$HOME/Documents/PlatformIO_project/EmbeddedSystem_Course_2026/FlightCtrl_STM32"
export HIL_DIR="$HOME/Documents/PlatformIO_project/EmbeddedSystem_Course_2026/FlightCtrl_Gazebo"
export BAUD_HIL=921600
export BAUD_LOG=115200
export JLINK="$HOME/.platformio/packages/tool-jlink/JLinkExe"
cd "$PROJ"
python3 -c "import serial" 2>/dev/null || python3 -m pip install --user pyserial==3.5
export DEV_LOG=$(python3 tools/serial_ports.py log)
export DEV_HIL=$(python3 tools/serial_ports.py hil)
git status --short
```

`DEV_LOG` 由 USB VID:PID `0403:6001` (FTDI FT232R, USART1 的 USB-RS232) 识别, `DEV_HIL` 由 `10c4:ea60` (CP210x, USART6 的 3.3 V TTL) 识别. `ttyUSB` 编号随 USB 枚举顺序变化, 不使用固定编号. 每次实验前 `git status --short` 为空.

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

基线: 2026-12-12 M2 新基线完成, 结果见 [实验文档](experiments.md). 模块可任意放置, 不要求水平; 绝对角度准确性需外部参考, 在标定阶段验证.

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
3. `experiments/run/m2_static.log` 中 600 s 静置滚转与俯仰标准差小于 $0.5^\circ$; 模块可任意放置.
4. 偏航只记录相对积分漂移, 不作为判据; 6 轴 IMU 无绝对航向.
5. I2C 单次读取小于 $0.6\ \text{ms}$.

## 4. M3 基础运行功能

目的: 计数器, RTC 时间戳, 按键事件, LED 异常显示, 启动横幅, 5 s 汇总与慢循环状态帧.

配置:

1. `Task_Status` 周期改为 50 ms, 慢循环每 2 次执行 1 次.
2. SW1/SW3 由 50 ms 扫描; SW2 保持 EXTI11, 在 M5 用于停止喂狗.
3. RTC 时间由备份寄存器标记, 首次上电设置, 后续复位保留.
4. USART6 发送改为 4 帧队列, `0x02` 与 `0x04` 共用 DMA 出口.
5. `tools/protocol_check.py` 增加 `0x04` 解析与计数核对.
6. TIM4 四路 PWM 启动, 怠速对应 1000 µs.

执行:

```bash
mkdir -p experiments/run
pio run 2>&1 | tee experiments/run/m3_build.log
pio run -t upload
```

先让开发板断电. 启动采集后再上电, 以记录无前缀的 `rst=POR` 启动横幅:

```bash
python3 tools/serial_capture.py --port "$DEV_LOG" --baud "$BAUD_LOG" --seconds 100 --out experiments/run/m3_boot_keys.log --prefix '[BOOT],[STAT],[KEY]' --dedup
```

采集期间依次执行:

1. 给开发板上电.
2. 上电约 10 s 后, 按下并松开 SW1, SW3, SW2 各一次, 每次保持约 0.5 s.
3. 按键完成约 10 s 后, 按一次 RESET 键.

协议检查:

```bash
python3 tools/protocol_check.py --port "$DEV_HIL" --baud "$BAUD_HIL" --frames 1000 2>&1 | tee experiments/run/m3_protocol.log
```

产物: `experiments/run/m3_build.log`, `experiments/run/m3_boot_keys.log`, `experiments/run/m3_protocol.log`; 代码位于 `Core/Src/app/app_tasks.c`, `Core/Src/app/protocol/` 与新增的计数器模块. SW2 的停狗功能在 M5 验收, 不在本阶段触发.

验收:

1. `experiments/run/m3_build.log` 最后一行包含 `SUCCESS`.
2. `experiments/run/m3_boot_keys.log` 含 `rst=POR` 与 `rst=PIN` 两条启动横幅; 每条包含 RTC 时间, 固件版本, 协议版本, 自检结果, 标定状态, PWM 状态与零偏, 并含进入主循环提示.
3. 每 5 s 一行汇总, 包含秒循环计数, 快循环计数, 慢循环计数, 发送计数, 接收计数, MPU6050 原始六轴与故障计数; 五个运行计数均在 0-9999, 且 `tx=fast+slow`.
4. SW1, SW3 与 SW2 的按下与抬起各出现一行事件日志.
5. LED1 正常 1 Hz 与 SW1 异常 2 Hz 已确认, 不作单独记录.
6. `experiments/run/m3_protocol.log` 中 `0x04` 平均帧间隔为 $100\ \text{ms} \pm 10\ \text{ms}$, 计数值与 USART1 汇总一致.
7. 开发板断电, 拔掉 MPU6050 全部四根线后上电, `0x04` 的 flags 为 `0x58`; 恢复接线并上电后回到 `0x00`. 四路 PWM 在两种状态下均保持 1000.
8. 启动横幅两次 `bz` 差值不超过 5%, 且 `cal=1`.

### 4.1 硬件操作验证

以下步骤在 M3 固件已烧录, 第 0 节环境变量已导出时执行. 采集工具使用当前 `tools/serial_capture.py`; 旧版 `readline()` 版本会重复尾字节, 不得用于归档. 烧录与采集不得并发执行.

#### 4.1.1 采集预检

```bash
python3 tools/serial_capture.py --port "$DEV_LOG" --baud "$BAUD_LOG" --seconds 6 --out experiments/run/m3_link_probe.log --prefix '[BOOT],[STAT],[KEY]' --dedup
grep -c '^\[STAT\]' experiments/run/m3_link_probe.log
```

预期 6 s 内出现 1-2 行 `[STAT]`, 或 0 行后接一行启动横幅. 若出现数十行以上重复片段, 确认使用的是当前采集工具, 并重新采集.

#### 4.1.2 SW1/SW3/SW2 按键

在 M3 上电后的 100 s 采集窗口内, 依次按下并松开 SW1, SW3, SW2 各一次, 每次保持约 0.5 s. 采集结束后提取按键事件:

```bash
grep '^\[KEY\]' experiments/run/m3_boot_keys.log
```

预期每个按键各出现两行:

```text
[KEY] <时间戳> SW1 press
[KEY] <时间戳> SW1 release
```

按下与抬起的时间差应约等于保持时长, 不应为同一时刻. LED1 正常 1 Hz, 按 SW1 后 2 Hz, 已确认, 不作单独记录.

用 `0x04` 交叉核对异常标志:

```bash
python3 tools/protocol_check.py --port "$DEV_HIL" --baud "$BAUD_HIL" --frames 200
```

异常显示时 `status_flags` 的 bit4 为 1, 即 `0x10`; 再次按下 SW1 后该位恢复 0. IMU 读取失败时 bit3 为 1, 即 `0x08`.

#### 4.1.3 自检失败与恢复

三个状态使用不同协议日志文件, 禁止覆盖. 自检状态用 `0x04` flags 核对, 不依赖 USART1; 正常时 bit3 与 bit6 均为 0, IMU 读取失败时 bit3 为 `0x08`, 标定无效时 bit6 为 `0x40`.

- 开发板断电, 拔掉 MPU6050 全部四根线, 目视确认插头离开排针, 再上电. 不能在上电后拔线: 运行期断开只置 bit3, 不置 bit6, 不能验证上电自检.

```bash
ls -l "$DEV_HIL"
python3 tools/protocol_check.py --port "$DEV_HIL" --baud "$BAUD_HIL" --frames 200 2>&1 | tee experiments/run/m3_selftest_disconnected_protocol.log
python3 tools/serial_capture.py --port "$DEV_LOG" --baud "$BAUD_LOG" --seconds 8 --out experiments/run/m3_selftest_disconnected_stat.log --prefix '[STAT]' --dedup
```

预期:

- `status_flags` 为 `0x58`: bit3 `0x08` 表示 I2C 失败, bit4 `0x10` 表示异常显示, bit6 `0x40` 表示标定无效.
- USART1 启动横幅 `imu` 非 0 且 `cal=0`; `[STAT]` 中 `ierr` 与 `fast` 相等, 六轴为 0, `us=0`.
- PD12-PD15 四路 PWM 均为 $1000\ \mu s$ 怠速; 寄存器检查见第 4.1.5 节.

- 保持断线固件运行, 先启动采集; 采集期间断电, 接回 MPU6050 四根线, 再上电. 日志首行可能是断线会话的最后一条 `[STAT]`, 其后的 `[BOOT]` 才是恢复会话.

```bash
python3 tools/serial_capture.py --port "$DEV_LOG" --baud "$BAUD_LOG" --seconds 25 --out experiments/run/m3_selftest_restored_boot.log --prefix '[BOOT],[STAT]' --dedup
python3 tools/protocol_check.py --port "$DEV_HIL" --baud "$BAUD_HIL" --frames 200 2>&1 | tee experiments/run/m3_selftest_restored_protocol.log
```

预期 `status_flags` 恢复为 `0x00`, 启动横幅 `imu=0 cal=1`.

若 `received=0` 或 `status_received=0`, 该次自检无效, 不是自检通过. 先确认 `$DEV_HIL` 仍存在, USART6 适配器仍在供电, 再重试; 不要用空的协议日志判定失败.

若 USART1 启动横幅也为空, 同时 USART6 无数据, 说明固件可能在调度器启动前阻塞. 用调试器读取 PC 判断阻塞位置, 并检查 PB6/PB7 是否被拉低; 必要时断电重启释放 I2C 总线. 当前固件不输出 `[BOOT] pre-init`.

#### 4.1.4 标定持久化

1. `experiments/run/m3_boot_keys.log` 含两条启动横幅: 第一条为 `rst=POR`, 第二条为 `rst=PIN`.
2. 记录两条横幅中的 `bz=<整数>` 与 `cal`.
3. 两次 `bz` 差值不超过 5%, 且 `cal=1`.
4. 断电会丢失备份域, 断电后的 `bz` 来自重新标定, 不能作为持久化判据; 持久化必须用 RESET 键验证.

`bz` 为陀螺 z 轴零偏的原始 LSB. 需要时可在第 4.1.5 节读取 `RTC->BKP5R` 低 16 位与 `bz` 对照.

#### 4.1.5 PWM 怠速与备份寄存器检查

使用 J-Link Commander 通过 SWD 读取存储器映射寄存器. 脚本命令含义:

1. `h`: 暂停内核, 保证读取值一致; 暂停时间仅为几条命令, 小于 IWDG 超时 1 s.
2. `mem 0x40000834,4` 至 `mem 0x40000840,4`: 每次读取 4 字节, 即一个 32 位寄存器. 四个地址分别是 TIM4 的 CCR1, CCR2, CCR3, CCR4.
3. `mem 0x40002864,4` 与 `mem 0x40002868,4`: 读取 RTC 的 BKP5R 与 BKP6R.
4. `g`: 恢复运行; `q`: 退出.

`grep '^4000'` 只保留存储器内容行, 去掉 J-Link 连接日志.

```bash
cat > experiments/run/m3_pwm_idle.jlink <<'EOF'
h
mem 0x40000834,4
mem 0x40000838,4
mem 0x4000083C,4
mem 0x40000840,4
mem 0x40002864,4
mem 0x40002868,4
g
q
EOF
"$JLINK" -device STM32F407VE -if SWD -speed 4000 -autoconnect 1 -CommanderScript experiments/run/m3_pwm_idle.jlink 2>&1 | grep '^4000' | tee experiments/run/m3_pwm_idle.log
```

预期:

- 四条 CCR 行均为 `F4 01 00 00`, 即 `0x000001F4 = 500`. TIM4 计数时钟 500 kHz, 每计数 2 µs, 500 计数对应 $1000\ \mu s$.
- `40002864` 为 BKP5R, 低 16 位为陀螺 z 零偏原始值 `bz`.
- `40002868` 为 BKP6R, 应为 `A5 B1 00 00`, 即魔数 `0xB1A5`.

## 5. M4 控制与混控

目的: 串级 PID, X 型混控, 200 Hz PWM 输出, 垂直起飞/悬停/降落与前进/后退/转向前进状态机.

执行:

```bash
mkdir -p experiments/run
pio run 2>&1 | tee experiments/run/m4_build.log
pio run -t upload
```

先确认 DISARMED 与 PWM 怠速:

```bash
python3 tools/serial_capture.py --port "$DEV_LOG" --baud "$BAUD_LOG" --seconds 12 --out experiments/run/m4_disarmed_uart.log --prefix '[BOOT],[STAT]' --dedup
python3 tools/protocol_check.py --port "$DEV_HIL" --baud "$BAUD_HIL" --frames 200 --cmd 0 --throttle 1000 2>&1 | tee experiments/run/m4_disarmed_protocol.log
```

硬件台架不装桨叶, 用 `0x03` 逐项检查状态与 PWM. `--sequence` 的每段为 `cmd:帧数`, 200 Hz 下 400 帧约 2 s:

```bash
python3 tools/protocol_check.py --port "$DEV_HIL" --baud "$BAUD_HIL" --sequence 5:50,1:400,2:400 2>&1 | tee experiments/run/m4_takeoff_hover.log
python3 tools/protocol_check.py --port "$DEV_HIL" --baud "$BAUD_HIL" --sequence 5:50,1:400,2:100,6:400 2>&1 | tee experiments/run/m4_forward.log
python3 tools/protocol_check.py --port "$DEV_HIL" --baud "$BAUD_HIL" --sequence 5:50,1:400,2:100,7:400 2>&1 | tee experiments/run/m4_backward.log
python3 tools/protocol_check.py --port "$DEV_HIL" --baud "$BAUD_HIL" --sequence 5:50,1:400,2:100,8:400 2>&1 | tee experiments/run/m4_turn_left.log
python3 tools/protocol_check.py --port "$DEV_HIL" --baud "$BAUD_HIL" --sequence 5:50,1:400,2:100,9:400 2>&1 | tee experiments/run/m4_turn_right.log
python3 tools/protocol_check.py --port "$DEV_HIL" --baud "$BAUD_HIL" --sequence 5:50,1:400,2:100,3:500 2>&1 | tee experiments/run/m4_land.log
python3 tools/protocol_check.py --port "$DEV_HIL" --baud "$BAUD_HIL" --sequence 5:50,1:400,4:200,5:200 2>&1 | tee experiments/run/m4_failsafe.log
```

每段以 `5:50` 的 `cmd=5` 归零到 DISARMED, 使各测试独立; 若当前处于 FAILSAFE, `cmd=5` 同时完成解除.

同时采集 USART1 的 `[FSM]` 迁移日志:

```bash
python3 tools/serial_capture.py --port "$DEV_LOG" --baud "$BAUD_LOG" --seconds 15 --out experiments/run/m4_fsm_uart.log --prefix '[BOOT],[STAT],[FSM],[KEY]' --dedup &
python3 tools/protocol_check.py --port "$DEV_HIL" --baud "$BAUD_HIL" --sequence 5:50,1:400,2:100,6:400 2>&1 | tee experiments/run/m4_fsm_protocol.log
wait
```

有上位机时执行 Gazebo 硬件在环:

```bash
cd "$HIL_DIR"
timeout 600 gz sim -r worlds/flightctrl_hil.sdf 2>&1 | tee "$PROJ/experiments/run/m4_gazebo.log"
cd "$PROJ"
```

示波器测量 PD12-PD15, 记录到 `experiments/run/m4_pwm.txt`.

产物: `experiments/run/m4_*`; 代码位于 `Core/Src/app/control/pid.c`, `Core/Src/app/control/mixer.c`, `Core/Src/app/control/flight_fsm.c`, `Core/Src/app/drivers/motor.c`.

验收:

1. `experiments/run/m4_build.log` 最后一行包含 `SUCCESS`.
2. PWM 频率为 $200\ \text{Hz} \pm 1\%$, 脉宽误差小于 $2\ \mu s$.
3. $10^\circ$ 阶跃上升时间小于 $0.2\ \text{s}$, 超调小于 20%.
4. 悬停油门为 $1606\ \mu s \pm 5\%$.
5. `cmd=1` 后 2 s 内由 DISARMED 进入 HOVER; `cmd=3` 后 2 s 内进入 DISARMED; `cmd=4` 立即进入 FAILSAFE; `cmd=5` 且故障清除后回到 DISARMED.
6. USART1 出现对应的状态迁移日志, `0x04` 的 `state` 与日志一致.
7. `0x02` 的 PWM 值与 TIM4 CCR 换算的脉宽一致, 误差小于 $2\ \mu s$.
8. `cmd=6` 的 `state=3`, 期望俯仰为 $-10^\circ$; `cmd=7` 的 `state=4`, 期望俯仰为 $+10^\circ$.
9. `cmd=8` 的 `state=5`, 偏航角以 $-30^\circ/\text{s}$ 累积; `cmd=9` 的 `state=6`, 偏航角以 $+30^\circ/\text{s}$ 累积. 六轴偏航存在漂移, 允许较大误差, 只检查方向与量级.
10. 平移与转向期间 `0x04` 的 flags bit0 与 bit1 为 0; 停止发送 `0x03` 100 ms 后 bit1 置位且进入 FAILSAFE.
11. 仿真模式下 `0x02` 的 `mode=1`, 实物模式为 `0`.

## 6. M5 故障处理

目的: IWDG 复位, RTC 备份寄存器重启计数, 通信失效保护, USART1 启动横幅.

执行:

```bash
mkdir -p experiments/run
pio run 2>&1 | tee experiments/run/m5_build.log
pio run -t upload
python3 tools/serial_capture.py --port "$DEV_LOG" --baud "$BAUD_LOG" --seconds 60 --out experiments/run/m5_uart.log
```

按下 SW2 后再次执行:

```bash
python3 tools/serial_capture.py --port "$DEV_LOG" --baud "$BAUD_LOG" --seconds 60 --out experiments/run/m5_uart_after.log
```

产物: `experiments/run/m5_*`; 代码位于 `Core/Src/app/status/`.

验收:

1. `experiments/run/m5_build.log` 最后一行包含 `SUCCESS`.
2. 按下 SW2 后 $1.0\ \text{s} \pm 0.1\ \text{s}$ 内复位.
3. `experiments/run/m5_uart_after.log` 中重启计数比 `experiments/run/m5_uart.log` 加一, 且启动横幅含复位原因.
4. 停止发送 `0x03` 100 ms 后 LED1 切换为 2 Hz, 油门回到 1000, `0x04` 的 flags bit1 置位; 恢复发送后清除.
5. 拔掉 USART6 后 100 ms 内 LED1 切换为 2 Hz, 油门回到 1000; USART1 记录设定超时事件.
6. 用调试器暂停 `Task_Comm` 超过 20 ms, `0x04` 的 flags bit5 置位, 油门回到 1000.

## 7. M6 硬件在环与冻结

目的: Gazebo 硬件在环连续运行, 文档冻结.

执行:

```bash
mkdir -p experiments/run
pio run 2>&1 | tee experiments/run/m6_build.log
pio run -t upload
cd "$HIL_DIR"
timeout 600 gz sim -r worlds/flightctrl_hil.sdf 2>&1 | tee "$PROJ/experiments/run/m6_gazebo.log"
cd "$PROJ"
markdownlint-cli2 "**/*.md" 2>&1 | tee experiments/run/m6_markdownlint.log
```

产物: `experiments/run/m6_*`.

验收:

1. `experiments/run/m6_build.log` 最后一行包含 `SUCCESS`.
2. `experiments/run/m6_gazebo.log` 对应连续运行 10 min 无模式切换, 无 IWDG 复位.
3. 端到端延迟小于 $10\ \text{ms}$.
4. `experiments/run/m6_markdownlint.log` 中 `0 issues`.

## 8. 静态检查

```bash
clang-format --dry-run --Werror Core/Src/app/**/*.c Core/Inc/app/**/*.h
pio run -t compiledb
mkdir -p experiments/run
gcc -std=c11 -Wall -Wextra -I Core/Inc tests/host/test_m4.c Core/Src/app/control/pid.c Core/Src/app/control/mixer.c Core/Src/app/control/flight_fsm.c -lm -o experiments/run/test_m4
experiments/run/test_m4 2>&1 | tee experiments/run/m4_unit_test.log
```

`compile_commands.json` 为生成物, 不提交. `tests/host/test_m4.c` 在主机上验证混控力矩回算, PID 方向与 FSM 迁移, 不依赖 HAL.

## 9. 交付前检查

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
