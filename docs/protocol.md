# 通信协议

本文件定义帧格式, 报文类型, 接收状态机与仿真传感器契约. 控制模型见 [设计文档](design.md), 任务调度与故障处理见 [软件架构](architecture.md).

## 1. 帧格式

所有报文统一为 20 字节定长帧, 小端字节序.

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
| `0x03` | 仿真环境/地面站 -> 飞控 | 抽象速度指令与模式 | 200 Hz, 仿真与实物均需 |
| `0x04` | 飞控 -> 仿真环境 | 慢循环状态与计数器 | 10 Hz |
| `0x05` | 仿真环境 -> 飞控 | 世界位姿真值 | 200 Hz, 仅仿真模式 |
| `0x06` | 仿真环境 -> 飞控 | 姿态真值 | 200 Hz, 仅仿真模式 |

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

| 偏移 | 长度 | 字段 | 类型 | 说明 |
| --- | --- | --- | --- | --- |
| 0 | 1 | dir_north | int8 | 北向方向, -1/0/1 |
| 1 | 1 | dir_east | int8 | 东向方向, -1/0/1 |
| 2 | 2 | speed_cms | uint16 | 水平速度幅值, cm/s; 斜向按方向模归一化 |
| 4 | 1 | dir_up | int8 | 垂直方向, +1 上升, -1 下降 |
| 5 | 2 | speed_v_cms | uint16 | 垂直速度幅值, cm/s |
| 7 | 1 | mode | uint8 | 抽象模式 |
| 8 | 6 | reserved | uint8[6] | 置 0 |

`mode` 取值:

| 值 | 模式 | 行为 |
| --- | --- | --- |
| 0 | MANUAL | 按 `dir_north`/`dir_east` 与 `speed_cms` 跟踪水平速度, 按 `dir_up` 与 `speed_v_cms` 跟踪垂直速度 |
| 1 | TAKEOFF | 水平速度归零, 垂直速度闭环爬升 |
| 2 | HOVER | 水平速度归零, 高度保持 |
| 3 | LAND | 水平速度归零, 垂直速度闭环下降到地面 |
| 4 | DISARM | 故障清除后回到 DISARMED |
| 6 | FORWARD | 固定 -10° 俯仰前飞, 不使用 0x03 速度字段 |
| 7 | BACKWARD | 固定 +10° 俯仰后退, 不使用 0x03 速度字段 |
| 8 | TURN_LEFT_FORWARD | 固定 -10° 俯仰并叠加 -30°/s 偏航 |
| 9 | TURN_RIGHT_FORWARD | 固定 -10° 俯仰并叠加 +30°/s 偏航 |

`0x03` 不包含姿态角、油门或偏航角; 方向与速度分开编码, 方向键只给 `dir_north`, `dir_east` 与 `dir_up`, 速度由独立按键写入 `speed_cms` 与 `speed_v_cms`.

`0x03` 是仿真与实物共用的唯一控制抽象. `0x05`/`0x06` 只在 HIL 中由仿真环境提供; 实物模式没有这两类帧, 飞控使用 MPU6050 与互补滤波. 上位机不修改 `0x02` 的 PWM, 也不参与状态机, 速度/高度/姿态环与混控. 六轴 IMU 的偏航角会漂移, 因此不设偏航角指令; 飞控只做偏航角速率阻尼.

`0x05` 载荷 (位姿, 仿真环境 -> 飞控, 200 Hz):

| 偏移 | 长度 | 字段 | 类型 | 缩放 |
| --- | --- | --- | --- | --- |
| 0 | 2 | x | int16 | 北向位置, cm |
| 2 | 2 | y | int16 | 东向位置, cm |
| 4 | 2 | z | int16 | 地向位置, cm |
| 6 | 2 | vx | int16 | 北向速度, cm/s |
| 8 | 2 | vy | int16 | 东向速度, cm/s |
| 10 | 2 | vz | int16 | 地向速度, cm/s |
| 12 | 2 | reserved | uint16 | 置 0 |

`0x06` 载荷 (姿态, 仿真环境 -> 飞控, 200 Hz):

| 偏移 | 长度 | 字段 | 类型 | 缩放 |
| --- | --- | --- | --- | --- |
| 0 | 2 | roll | int16 | $\times100$, 度, FRD |
| 2 | 2 | pitch | int16 | $\times100$, 度, FRD |
| 4 | 2 | yaw | int16 | $\times100$, 度, FRD |
| 6 | 2 | p | int16 | $\times10$, 度/秒 |
| 8 | 2 | q | int16 | $\times10$, 度/秒 |
| 10 | 2 | r | int16 | $\times10$, 度/秒 |
| 12 | 2 | reserved | uint16 | 置 0 |

飞控在 HIL 模式下用 `0x05` 做速度与高度外环, 用 `0x06` 的真实姿态做姿态内环, 避免加速度计在线加速度下的姿态偏差; `0x01` 仅提供角速度. `0x01` 超时 100 ms 时回退板载 MPU6050; `0x05`/`0x06` 超时后对应外环或姿态真值不再覆盖; 非 DISARMED 状态若同时失去有效 `0x03` 设定帧, 100 ms 后进入 FAILSAFE.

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

解析器采用与飞行状态机相同风格的函数指针查表结构, 五个状态各对应一个字节处理函数:

```c
typedef enum { RX_HEAD1 = 0, RX_HEAD2, RX_LEN, RX_BODY, RX_CHECKSUM, RX_STATE_COUNT } RxState;
typedef void (*RxStateHandler)(uint8_t byte);
static const RxStateHandler rx_state_handler_table[RX_STATE_COUNT] = {
    [RX_HEAD1] = rx_state_head1,
    [RX_HEAD2] = rx_state_head2,
    [RX_LEN] = rx_state_len,
    [RX_BODY] = rx_state_body,
    [RX_CHECKSUM] = rx_state_checksum,
};
```

`rx_byte` 按 `rx_state` 查表调用对应处理函数; 每个处理函数读取一个字节并更新 `rx_state`, 需要时写入 `frame` 与 `frame_idx`. 状态越界时回到 `RX_HEAD1`.

状态序列:

1. `RX_HEAD1`: 寻找 `0xAA`.
2. `RX_HEAD2`: 寻找 `0x55`, 失败退回 `RX_HEAD1`.
3. `RX_LEN`: 校验等于 20, 失败退回 `RX_HEAD1`.
4. `RX_BODY`: 接收 ID, CNT 与 14 字节载荷共 16 字节.
5. `RX_CHECKSUM`: 校验整帧异或为 0, 通过后调用 `dispatch_frame`, 随后回到 `RX_HEAD1`.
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
3. 非 DISARMED 状态 100 ms 内没有有效 `0x03` 时进入失效保护: 期望姿态置水平, 油门置 1000, flags bit1 置位; DISARMED 下无有效帧保持解除.
4. 实物模式下 MPU6050 读取失败时, 保持上一次有效姿态最多 20 ms, 超过后进入失效保护.
5. `mode=0` 可从 DISARMED 直接进入速度模式; LAND 中 `mode=1/2/0/6--9` 可转回 TAKEOFF/HOVER/MANUAL/方向状态, 触地或静止判定后自动解除.
6. `0x03` 的 `mode` 驱动飞行状态: 0 速度, 1 起飞, 2 悬停, 3 受控降落, 4 解除, 6--9 固定方向/转向; 设定帧超时进入 FAILSAFE. 当前 GUI 与终端守护进程只发送 mode 0--4.
7. 设定超时, 传感器超时, I2C 连续失败均使 LED 切换到 2 Hz; 有效数据恢复后清除.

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
