# 通信协议

本文件定义帧格式, 报文类型, 接收状态机与仿真传感器契约. 控制模型见 [设计文档](design.md), 任务调度与故障处理见 [软件架构](architecture.md).

## 1. 帧格式

三类报文统一为 20 字节定长帧, 小端字节序.

| 字节 | 名称 | 说明 |
| --- | --- | --- |
| 0 | HEAD1 | 固定 `0xAA` |
| 1 | HEAD2 | 固定 `0x55` |
| 2 | LEN | 整帧字节数, 固定 20 |
| 3 | ID | 报文类型 |
| 4 | CNT | 发送计数, 模 256 |
| 5-18 | PAYLOAD | 14 字节 |
| 19 | CHECKSUM | 字节 0-18 的逐字节异或 |

校验:

$$
\mathrm{CHECKSUM} = \bigoplus_{i=0}^{18} \mathrm{Byte}_i
$$

接收方对整帧 20 字节求异或, 结果为 0 则通过.

## 2. 报文类型

| ID | 方向 | 用途 | 频率 |
| --- | --- | --- | --- |
| `0x01` | 仿真环境 -> 飞控 | 仿真传感器原始数据 | 200 Hz, 仅仿真模式 |
| `0x02` | 飞控 -> 仿真环境 | PWM 与状态遥测 | 200 Hz |
| `0x03` | 仿真环境/地面站 -> 飞控 | 姿态, 油门设定与飞行命令 | 200 Hz, 仿真与实物均需 |
| `0x04` | 飞控 -> 仿真环境 | 慢循环状态与计数器 | 10 Hz |

`0x02` 保留 200 Hz, 用于 HIL 闭环; 慢循环状态报文由 `0x04` 承担. `0x04` 由 100 ms 慢循环发送, 同时承载 0-9999 计数器与飞行状态.

`0x01` 载荷:

| 偏移 | 长度 | 字段 | 类型 | 缩放 |
| --- | --- | --- | --- | --- |
| 0 | 2 | ax | int16 | 8192 LSB/g |
| 2 | 2 | ay | int16 | 8192 LSB/g |
| 4 | 2 | az | int16 | 8192 LSB/g |
| 6 | 2 | gx | int16 | 16.4 LSB/(°/s) |
| 8 | 2 | gy | int16 | 16.4 LSB/(°/s) |
| 10 | 2 | gz | int16 | 16.4 LSB/(°/s) |
| 12 | 2 | reserved | uint16 | 置 0 |

`0x02` 载荷:

| 偏移 | 长度 | 字段 | 类型 | 说明 |
| --- | --- | --- | --- | --- |
| 0 | 2 | pwm1 | uint16 | 微秒 |
| 2 | 2 | pwm2 | uint16 | 微秒 |
| 4 | 2 | pwm3 | uint16 | 微秒 |
| 6 | 2 | pwm4 | uint16 | 微秒 |
| 8 | 1 | mode | uint8 | 0 实物, 1 仿真 |
| 9 | 1 | flags | uint8 | bit0 传感器超时, bit1 设定超时, bit2 饱和, bit3 I2C 失败, bit4 异常显示, bit5 任务失活或控制超时, bit6 标定无效, bit7 通信错误 |
| 10 | 2 | last_cnt | uint16 | 最近一帧有效报文的 CNT |
| 12 | 2 | ctrl_time | uint16 | 控制任务耗时, 0.1 ms 单位 |

当前固件已接入控制环: `pwm1` 至 `pwm4` 为 TIM4 实际输出脉宽; `mode` 为 0 实物, 1 仿真; `flags` 取当前状态标志; `ctrl_time` 为控制任务耗时, 0.1 ms 单位; `last_cnt` 取最近一帧有效报文的 `CNT`.

`0x03` 载荷:

| 偏移 | 长度 | 字段 | 类型 | 缩放 |
| --- | --- | --- | --- | --- |
| 0 | 2 | roll_d | int16 | $\times100$, 度 |
| 2 | 2 | pitch_d | int16 | $\times100$, 度 |
| 4 | 2 | yaw_d | int16 | $\times100$, 度 |
| 6 | 2 | throttle | uint16 | 微秒, 1000-2000 |
| 8 | 1 | cmd | uint8 | 飞行命令 |
| 9 | 5 | reserved | uint8[5] | 置 0 |

`cmd` 取值:

| 值 | 命令 | 行为 |
| --- | --- | --- |
| 0 | 手动 | 进入 MANUAL, 直接使用 roll, pitch, yaw, throttle 设定 |
| 1 | 起飞 | 油门由 1000 斜坡升至悬停油门, 进入 TAKEOFF |
| 2 | 悬停 | 进入 HOVER, 保持水平姿态与悬停油门 |
| 3 | 降落 | 油门由悬停值斜坡降至 1000, 进入 LAND |
| 4 | 停止 | 立即置水平姿态与 1000 油门, 进入 FAILSAFE |
| 5 | 解除 | FAILSAFE 且故障清除时回到 DISARMED |
| 6 | 前进 | 进入 FORWARD, 俯仰 $-10^\circ$, 悬停油门 |
| 7 | 后退 | 进入 BACKWARD, 俯仰 $+10^\circ$, 悬停油门 |
| 8 | 左转前进 | 进入 TURN_LEFT_FORWARD, 俯仰 $-10^\circ$, 偏航角以 $-30^\circ/\text{s}$ 累积 |
| 9 | 右转前进 | 进入 TURN_RIGHT_FORWARD, 俯仰 $-10^\circ$, 偏航角以 $+30^\circ/\text{s}$ 累积 |

`0x04` 载荷:

| 偏移 | 长度 | 字段 | 类型 | 说明 |
| --- | --- | --- | --- | --- |
| 0 | 2 | fast_cnt | uint16 | 快循环计数, 0-9999 |
| 2 | 2 | slow_cnt | uint16 | 慢循环计数, 0-9999 |
| 4 | 2 | second_cnt | uint16 | 秒循环计数, 0-9999 |
| 6 | 2 | tx_cnt | uint16 | 报文发送计数, 0-9999 |
| 8 | 2 | rx_cnt | uint16 | 正确接收计数, 0-9999 |
| 10 | 1 | state | uint8 | 飞行状态 |
| 11 | 1 | flags | uint8 | bit0 传感器超时, bit1 设定超时, bit2 饱和, bit3 I2C 失败, bit4 异常显示, bit5 任务失活或控制超时, bit6 标定无效, bit7 通信错误 |
| 12 | 2 | reserved | uint16 | 置 0 |

`state` 取值: 0 DISARMED, 1 TAKEOFF, 2 HOVER, 3 FORWARD, 4 BACKWARD, 5 TURN_LEFT_FORWARD, 6 TURN_RIGHT_FORWARD, 7 LAND, 8 FAILSAFE, 9 MANUAL.

## 3. 接收状态机与丢包判定

USART6 采用 `HAL_UARTEx_ReceiveToIdle_DMA` 循环接收 [2]. IDLE, 半满与全满事件进入 `HAL_UARTEx_RxEventCallback`, 回调以 DMA 剩余计数之差确定新增字节区间, 写入 1024 B 环形缓冲区; 解析任务 `UartProtocol_Process` 从缓冲区逐字节取数. 缓冲区满时丢弃新字节并累加 `overflow`.

状态机:

1. `HEAD1`: 寻找 `0xAA`.
2. `HEAD2`: 寻找 `0x55`, 失败退回 `HEAD1`.
3. `LEN`: 校验等于 20, 失败退回 `HEAD1`.
4. `FRAME`: 接收 ID, CNT 与 14 字节载荷.
5. `CHECKSUM`: 校验整帧异或为 0.
6. 按 ID 分发. 未知 ID 直接丢弃, 当前不单独计数.

丢包判定: 同一 ID 的 `CNT` 应为上一帧 `CNT + 1` (模 256). 不连续时丢包计数加一, 当前帧仍然有效. 该判据只检测缺口, 不重传.

丢包统计按报文 ID 分槽保存 `last_cnt` 与 `have_last`, `0x01` 与 `0x03` 分别判定. `stats.last_cnt` 与 `0x02` 的 `last_cnt` 字段仍取最近一帧有效报文的 CNT, 不区分通道, 只供仿真环境观察, 不参与丢包判定.

运行计数器与上述内部统计分开:

1. `rx_cnt` 在任一已知 ID 的帧通过校验后加一, 按 0-9999 回绕.
2. `tx_cnt` 在任一 `0x02` 或 `0x04` 帧提交发送队列时加一, 按 0-9999 回绕.
3. `fast_cnt`, `slow_cnt`, `second_cnt` 分别由 5 ms, 100 ms, 1 s 周期递增.
4. `0x04` 输出五个计数的当前值; USART1 每 5 s 汇总同样输出.

## 4. 模式切换与失效保护

1. 连续 3 帧有效 `0x01` 后进入仿真模式, 传感器数据取 `0x01` 最新帧.
2. 100 ms 内没有有效 `0x01` 时退回实物模式, 传感器数据取 I2C.
3. 100 ms 内没有有效 `0x03` 时进入失效保护: 期望姿态置水平, 油门置 1000, flags bit1 置位.
4. 实物模式下 MPU6050 读取失败时, 保持上一次有效姿态最多 20 ms, 超过后进入失效保护.
5. `0x03` 的 `cmd` 驱动飞行状态机: 起飞与降落按时间斜坡, 悬停保持姿态, 停止立即进入 FAILSAFE.
6. 设定超时, 传感器超时, I2C 连续失败均使 LED 切换到 2 Hz; 有效数据恢复后清除.

模式切换采用计数滞回, 避免单帧丢失造成抖动.

当前固件已实现连续 3 帧 `0x01` 确认与 100 ms 超时回退 I2C; 设定帧超时与 I2C 连续失败进入 FAILSAFE; LED 在上述超时期间切换为 2 Hz.

## 5. 仿真传感器的生成契约

本节是 `0x01` 载荷的生成契约, 由 `FlightCtrl_Gazebo` 仓库实现. Gazebo 模型为 FLU (x 前, y 左, z 上), 飞控机体系为 FRD (x 前, y 右, z 下), 量化前先对 $y$ 与 $z$ 轴的加速度与角速度取反:

$$
a_x^{FRD}=a_x^{FLU},\quad a_y^{FRD}=-a_y^{FLU},\quad a_z^{FRD}=-a_z^{FLU}
$$

再由 Gazebo 真值计算比力与角速度 [3], 按 MPU6050 量程量化 \[4\]\[5\]:

$$
a_{raw} = \mathrm{round}\left(\frac{f_b}{g_0}\times8192\right),\quad
\omega_{raw} = \mathrm{round}\left(\omega\frac{180}{\pi}\times16.4\right)
$$

噪声与零偏在量化前叠加. 静止时 $a_{z,raw} \approx -8192$. 飞控不区分数据来源, 只按同一量程换算.

MPU6050 寄存器配置 \[4\]\[5\]:

| 寄存器 | 地址 | 值 | 含义 |
| --- | --- | --- | --- |
| `PWR_MGMT_1` | `0x6B` | `0x01` | 解除休眠, 时钟取陀螺 PLL |
| `SMPLRT_DIV` | `0x19` | `4` | 采样率 $1000/(1+4) = 200\ \text{Hz}$ |
| `CONFIG` | `0x1A` | `0x03` | DLPF 44 Hz (加速度) / 42 Hz (陀螺) |
| `GYRO_CONFIG` | `0x1B` | `0x18` | $\pm2000^\circ/\text{s}$, 16.4 LSB/(°/s) |
| `ACCEL_CONFIG` | `0x1C` | `0x08` | $\pm4g$, 8192 LSB/g |
| `WHO_AM_I` | `0x75` | 读回 `0x68` | 器件识别 |
