# 计划书: 基于 STM32F407 与 Gazebo 的四旋翼飞控仿真原型

**项目定位**: 以 STM32F407VET6 为核心，基于纯 C 语言与 FreeRTOS 构建。结合 Gazebo Harmonic 实现硬件在环（HIL）仿真。下位机完整实现真实飞控逻辑（I2C 传感器读取、串级 PID、PWM 输出），上位机作为物理引擎与传感器信号模拟器。

**指导原则**: 控制算法与硬件驱动严格解耦；STM32 端以真实外设接口为唯一数据源；所有时空参数必须与物理公式对应；每一项任务调度与通信机制均需给出确定性的时间约束。

## 目录

- [计划书: 基于 STM32F407 与 Gazebo 的四旋翼飞控仿真原型](#计划书-基于-stm32f407-与-gazebo-的四旋翼飞控仿真原型)
  - [目录](#目录)
  - [1. 系统模型与假设](#1-系统模型与假设)
    - [1.1 硬件基线与物理参数](#11-硬件基线与物理参数)
    - [1.2 坐标系与状态变量定义](#12-坐标系与状态变量定义)
    - [1.3 虚实等价映射假设](#13-虚实等价映射假设)
  - [2. 通信协议与数据流](#2-通信协议与数据流)
    - [2.1 报文格式定义](#21-报文格式定义)
    - [2.2 Payload 定点数转换](#22-payload-定点数转换)
    - [2.3 接收状态机与丢包判定](#23-接收状态机与丢包判定)
  - [3. 控制算法与软件架构](#3-控制算法与软件架构)
    - [3.1 姿态控制律推导](#31-姿态控制律推导)
    - [3.2 控制分配矩阵 (Mixer)](#32-控制分配矩阵-mixer)
    - [3.3 FreeRTOS 任务调度设计](#33-freertos-任务调度设计)
    - [3.4 状态监控与故障处理](#34-状态监控与故障处理)
  - [4. STM32CubeMX 详细配置](#4-stm32cubemx-详细配置)
    - [4.1 引脚分配与外设模式声明](#41-引脚分配与外设模式声明)
      - [4.1.1 调试、按键与 LED](#411-调试按键与-led)
      - [4.1.2 串口通信](#412-串口通信)
      - [4.1.3 电机 PWM (TIM4)](#413-电机-pwm-tim4)
      - [4.1.4 传感器 I2C (I2C1)](#414-传感器-i2c-i2c1)
    - [4.2 通信与执行器外设参数](#42-通信与执行器外设参数)
      - [4.2.1 USART1（ASCII 调试日志）](#421-usart1ascii-调试日志)
      - [4.2.2 USART6（Gazebo 二进制报文）](#422-usart6gazebo-二进制报文)
      - [4.2.3 TIM4（四路电机 PWM）](#423-tim4四路电机-pwm)
      - [4.2.4 I2C1（MPU6050）](#424-i2c1mpu6050)
    - [4.3 RTC 激活与时钟树配置](#43-rtc-激活与时钟树配置)
    - [4.4 FreeRTOS 与 HAL 时基分离](#44-freertos-与-hal-时基分离)
    - [4.5 中断优先级与外设异常配置](#45-中断优先级与外设异常配置)
    - [4.6 工程生成设置](#46-工程生成设置)
    - [4.7 配置顺序的因果链](#47-配置顺序的因果链)
  - [5. 接口与用法](#5-接口与用法)
    - [5.1 编译与工程依赖](#51-编译与工程依赖)
    - [5.2 虚实切换接口](#52-虚实切换接口)
  - [6. 目录结构](#6-目录结构)
  - [7. 步骤与里程碑](#7-步骤与里程碑)
  - [8. 风险与备选方案](#8-风险与备选方案)

## 1. 系统模型与假设

### 1.1 硬件基线与物理参数

目标硬件为 STM32F407VET6 (ARM Cortex-M4F，带 FPU)。
由于当前工程解耦机械设计，四旋翼的物理参数采用理论建议值。这些参数定义在 `vehicle_cfg.h` 中，供下位机混控与上位机 Gazebo 模型共用：
*   **质量**: $m = 1.5\text{ kg}$
*   **转动惯量**: $J_x = J_y = 0.02\text{ kg}\cdot\text{m}^2$, $J_z = 0.04\text{ kg}\cdot\text{m}^2$
*   **臂长**: $d = 0.225\text{ m}$ (轴距 450mm)
*   **电机推力系数**: $k_T = 1.0 \times 10^{-5}\text{ N}/s^2$ (与 PWM 占空比映射相关)
*   **反扭矩系数**: $c = 1.0 \times 10^{-7}\text{ N}\cdot\text{m}/s^2$

### 1.2 坐标系与状态变量定义

建立地球固连惯性系 $E$ 与机体坐标系 $B$。
系统的核心状态向量为欧拉角 $\Theta = [\phi, \theta, \psi]^T$ 与机体角速度 $\omega = [p, q, r]^T$。
串级 PID 的输出为期望力矩 $\tau = [\tau_x, \tau_y, \tau_z]^T$ 与总推力 $T_d$。

### 1.3 虚实等价映射假设

物理系统的平动与转动由刚体动力学方程决定。为使同一套代码既能在实物上运行，又能在仿真中运行，必须建立传感器与执行器的等价映射。

1.  **传感器映射**：真实传感器 MPU6050 通过 I2C 输出三轴加速度与角速度。仿真时，Gazebo 提供四元数与机体系角速度。上位机将 Gazebo 位姿转换为欧拉角，叠加高斯噪声与零偏后，按定点数格式打包为 14 字节报文下发。STM32 视其与 I2C 读取的数据同构。
2.  **执行器映射**：STM32 控制器输出四路 PWM 波（范围 $1000-2000\mu s$）。仿真时，该 PWM 值通过串口回传至上位机。上位机根据 $T_i = k_T (\delta_i - 1000)^2$ 计算旋翼升力，并施加于 Gazebo 模型。

## 2. 通信协议与数据流

### 2.1 报文格式定义

采用固定长度 14 字节报文，波特率设置为 $921600\text{ bps}$。报文格式严格遵循定义：

| 字节 | 名称     | 说明                                          |
| :--- | :------- | :-------------------------------------------- |
| 0    | HEAD1    | 报文头 1，固定为 `0xAA`                       |
| 1    | HEAD2    | 报文头 2，固定为 `0x55`                       |
| 2    | LEN      | 固定为 14                                     |
| 3    | ID       | 报文 ID，`0x01` 为状态下行，`0x02` 为控制上行 |
| 4    | CNT      | 计数，范围 $0-255$                            |
| 5-12 | PAYLOAD  | 有效载荷，固定 8 字节                         |
| 13   | CHECKSUM | 前 13 个字节逐项异或                          |

校验算法：
$$
\text{CHECKSUM} = \bigoplus_{i=0}^{12} \text{Byte}_i
$$
接收方校验时，计算前 14 个字节的异或和，若为 0，则通过。

### 2.2 Payload 定点数转换

由于 8 字节无法承载 4 个 float 型物理量，采用定点数转换。

**ID = 0x01 (上位机 -> STM32)**:
| 偏移 | 长度 | 字段     | 类型     | 缩放         |
| :--- | :--- | :------- | :------- | :----------- |
| 0    | 2    | roll     | int16_t  | $\times 100$ |
| 2    | 2    | pitch    | int16_t  | $\times 100$ |
| 4    | 2    | yaw      | int16_t  | $\times 100$ |
| 6    | 2    | throttle | uint16_t | $1000-2000$  |

**ID = 0x02 (STM32 -> 上位机)**:
| 偏移 | 长度 | 字段  | 类型     | 缩放 |
| :--- | :--- | :---- | :------- | :--- |
| 0    | 2    | PWM 1 | uint16_t | 无   |
| 2    | 2    | PWM 2 | uint16_t | 无   |
| 4    | 2    | PWM 3 | uint16_t | 无   |
| 6    | 2    | PWM 4 | uint16_t | 无   |

### 2.3 接收状态机与丢包判定

串口接收采用中断 + 环形缓冲区。`Task_Slow` 中运行状态机解析数据：
1.  状态 0：寻找 `0xAA`。
2.  状态 1：寻找 `0x55`，若不是则退回状态 0。
3.  状态 2：接收剩余 12 字节。
4.  校验 `LEN == 14` 且异或和等于 0。
5.  判断 `CNT` 是否为上一帧 `CNT + 1`（对 256 取模）。由于丢包检测原理为寻找序列号缺口，若不符合，丢包计数加一，但数据依然有效。

## 3. 控制算法与软件架构

### 3.1 姿态控制律推导

采用串级 PID 控制。外环为角度环，内环为角速度环。控制周期 $T_s = 10\text{ ms}$。

**外环 (角度环)**: 根据期望角度 $\Theta_d$ 与实际角度 $\Theta$ 计算期望角速度 $\omega_d$。
$$
\omega_{d,k} = K_{p,\Theta} (\Theta_{d,k} - \Theta_k)
$$

**内环 (角速度环)**: 根据期望角速度 $\omega_d$ 与测量角速度 $\omega$ 计算力矩。实现时采用抗积分饱和限制。
$$
\tau_k = K_{p,\omega} e_k + K_{i,\omega} \sum_{j=0}^{k} e_j T_s + \frac{K_{d,\omega}}{T_s} (e_k - e_{k-1})
$$
其中 $e_k = \omega_{d,k} - \omega_k$。

### 3.2 控制分配矩阵 (Mixer)

四旋翼为 X 型布局。力矩由四个电机推力差动产生。由推力 $T_i$ 与力矩 $\tau$ 的关系，可得混合矩阵 $M$。

$$
\begin{bmatrix} T_d \\ \tau_x \\ \tau_y \\ \tau_z \end{bmatrix} =
\begin{bmatrix}
1 & 1 & 1 & 1 \\
0 & -d & 0 & d \\
d & 0 & -d & 0 \\
-c & c & -c & c
\end{bmatrix}
\begin{bmatrix} T_1 \\ T_2 \\ T_3 \\ T_4 \end{bmatrix}
$$

令 $M$ 为系数矩阵。求得单个电机所需推力 $T_i$ 后，根据 $T_i = k_T \delta_i^2$，反解出占空比 $\delta_i = \sqrt{\max(T_i/k_T, 0)}$。再通过线性映射将其转换为 PWM 寄存器计数值。

### 3.3 FreeRTOS 任务调度设计

系统主频设置为 $168\text{ MHz}$，开启 FPU。任务调度依赖于系统 Tick 与硬件定时器。

| 任务名      | 优先级 | 周期     | 核心逻辑                                                                             |
| :---------- | :----- | :------- | :----------------------------------------------------------------------------------- |
| `Task_Fast` | 4      | 10ms     | 读取传感器 (I2C 或全局模拟变量)，执行姿态解算，运行串级 PID 与混控，输出 PWM，喂狗。 |
| `Task_Slow` | 3      | 100ms    | 运行协议接收状态机，组包并发送 0x02 报文，处理全局计数变量。                         |
| `Task_Sec`  | 2      | 1s       | 翻转 LED1，处理秒级计数逻辑。                                                        |
| `Task_Log`  | 1      | 事件触发 | 通过 UART1 打印带时间戳的状态信息。                                                  |

*注：所有任务的执行时间必须小于其周期。`Task_Fast` 使用硬实时调度，避免被低优先级任务抢占。*

### 3.4 状态监控与故障处理

1.  **看门狗 (IWDG)**：超时设为 1s。`Task_Fast` 末尾喂狗。配置 SW2 触发外部中断，中断服务函数将 `wdg_pause` 标志置 1。`Task_Fast` 检测到该标志后停止喂狗，验证系统复位逻辑。
2.  **重启计数**：每次启动时从备份寄存器 (BKP) 读取重启次数并加一存回，通过 UART1 打印该次数。
3.  **状态显示**：正常运行时 LED1 以 $1\text{ Hz}$ 闪烁。若 200ms 内未收到串口有效报文，视为通信异常，LED1 切换为 $2\text{ Hz}$ 闪烁。

## 4. STM32CubeMX 详细配置

本节按因果依赖顺序排列：先声明引脚与外设模式，再分配时钟，然后处理 FreeRTOS 与 HAL 的时基冲突，最后配置中断与看门狗。每一步均给出可核对的具体数值。

### 4.1 引脚分配与外设模式声明

所有引脚复用必须在 Pinout 视图中先行确定。以下配置基于 STM32F407VET6 的默认复用映射，并避让已有硬件连接。

#### 4.1.1 调试、按键与 LED

1. **SYS**：Debug 选择 `Serial Wire`，占用 PA13 (SWDIO) 与 PA14 (SWCLK)。
2. **按键输入**：PE10 (SW1)、PE11 (SW2)、PE12 (SW3) 均配置为 `GPIO_Input`，内部上拉 (`Pull-up`)。此步骤仅声明输入模式；PE11 的 EXTI 中断能力将在 4.5 节单独使能，不在引脚模式下直接声明为 EXTI，以避免与后续可能的复用冲突。
3. **LED 输出**：PE13 (LED1)、PE14 (LED2)、PE15 (LED3) 配置为 `GPIO_Output`，初始电平 `High` (若硬件为低电平点亮则改为 `Low`)。对应的 User Label 可分别命名为 `LED1`、`LED2`、`LED3`。

#### 4.1.2 串口通信

4. **USART1**：Mode 选择 `Asynchronous`。默认引脚 PA9 (TX) / PA10 (RX)，用于 ASCII 调试日志输出。
5. **USART6**：Mode 选择 `Asynchronous`。默认引脚 PC6 (TX) / PC7 (RX)，用于与上位机 Gazebo 桥接的二进制报文通信。

#### 4.1.3 电机 PWM (TIM4)

6. **TIM4**：Channel 1–4 均设为 `PWM Generation CHx`。
   - 对应引脚：**PD12 (CH1)、PD13 (CH2)、PD14 (CH3)、PD15 (CH4)**。
   - 参数：Prescaler = 167 (计数时钟 500 kHz)，Counter Period = 2499 (周期 200 Hz)，Pulse 初值 = 500 (对应 1000 μs)。

#### 4.1.4 传感器 I2C (I2C1)

7. **I2C1**：Mode 选择 `I2C`，Speed Mode 设为 `Fast Mode` (400 kHz)。
   - 使用默认引脚：**PB6 (I2C1_SCL) / PB7 (I2C1_SDA)**，用于连接 MPU6050。

### 4.2 通信与执行器外设参数

此步骤在 Connectivity 与 Timers 分类下完成外设激活与参数设定。

#### 4.2.1 USART1（ASCII 调试日志）

- Mode：`Asynchronous`。
- 引脚：PA9 (TX) / PA10 (RX)。
- Baud Rate：`115200` Bits/s。
- Word Length：8 Bits；Parity：None；Stop Bits：1。

#### 4.2.2 USART6（Gazebo 二进制报文）

- Mode：`Asynchronous`。
- 引脚：PC6 (TX) / PC7 (RX)。
- Baud Rate：`921600` Bits/s。USART6 挂载于 APB2（84 MHz），CubeMX 会自动计算 `USARTDIV ≈ 5.696`，无需手动干预。
- 其余参数与 USART1 相同。

#### 4.2.3 TIM4（四路电机 PWM）

- Clock Source：`Internal Clock`。
- Channel 1–4：全部设为 `PWM Generation CHx`。
- 引脚对应：PD12 (CH1)、PD13 (CH2)、PD14 (CH3)、PD15 (CH4)。
- 参数页（Parameter Settings）：
  - **Prescaler**：`167`。TIM4 挂载于 APB1 定时器时钟（84 MHz），84 MHz / (167+1) = **500 kHz** 计数时钟。
  - **Counter Period (ARR)**：`2499`。PWM 频率 = 500 kHz / (2499+1) = **200 Hz**。若需 400 Hz，则 ARR 应设为 `1249`（500 kHz / 1250 = 400 Hz）。本项目取 200 Hz。
  - **Pulse**：初始值设为 `500`（对应 1000 μs，因为 500 kHz 下每计数 1 次为 2 μs，500 次 = 1000 μs）。占空比范围映射为 500–1000，对应 1000–2000 μs。
  - CH Polarity：`High`。

#### 4.2.4 I2C1（MPU6050）

- Mode：`I2C`。
- 引脚：PB6 (I2C1_SCL) / PB7 (I2C1_SDA)。
- **I2C Speed Mode**：`Fast Mode`。
- **I2C Clock Speed**：`400000` Hz。

### 4.3 RTC 激活与时钟树配置

**顺序关键**：必须先激活 RTC，时钟树中的 RTC MUX 才会解除灰色。

1. **激活 RTC**：在 `Timers` → `RTC` 中，勾选 `Activate Clock Source` 与 `Activate Calendar`。
2. **RCC 声明**：
   - HSE：`Crystal/Ceramic Resonator`。
   - LSE：`Crystal/Ceramic Resonator`。
3. **Clock Configuration 页面**：
   - **PLL Source**：`HSE`。
   - **PLL 参数**：根据板载 HSE 频率设定，目标是 SYSCLK = 168 MHz。
     - 若 HSE = **8 MHz**：PLLM = `8`，PLLN = `336`，PLLP = `2`。验算：8 MHz / 8 = 1 MHz；1 MHz × 336 = 336 MHz；336 MHz / 2 = 168 MHz。
     - 若 HSE = **25 MHz**：PLLM = `25`，PLLN = `336`，PLLP = `2`。验算：25 MHz / 25 = 1 MHz；1 MHz × 336 = 336 MHz；336 MHz / 2 = 168 MHz。
   - **AHB Prescaler**：`/1`，HCLK = 168 MHz。
   - **APB1 Prescaler**：`/4`，PCLK1 = 42 MHz；APB1 Timer Clocks = 84 MHz。
   - **APB2 Prescaler**：`/2`，PCLK2 = 84 MHz；APB2 Timer Clocks = 168 MHz（USART6 挂载于 APB2，84 MHz 为外设时钟）。
   - **RTC Clock MUX**：选择 `LSE`（外部 32.768 kHz 晶振），用于高精度绝对时间戳。

### 4.4 FreeRTOS 与 HAL 时基分离

FreeRTOS 调度器独占 SysTick 产生 1 ms 节拍；HAL 库的 `HAL_Delay()` 与超时机制若继续使用 SysTick，会在调度器启动后永久阻塞。必须将 HAL 时基切换到独立的基本定时器。

1. **SYS → Timebase Source**：从 `SysTick` 改为 `TIM6`。TIM6 为基本定时器，无输入输出通道，专用于时基。
2. **FREERTOS 配置**：
   - Interface：`CMSIS_V1`。
   - `TICK_RATE_HZ`：`1000`。
   - Memory Management：`heap_4`。
   - `USE_IDLE_HOOK`：`Enabled`。
   - SysTick 优先级：保持默认最低（通常为 15）。

### 4.5 中断优先级与外设异常配置

1. **NVIC Priority Group**：`4 bits for pre-emption priority`（16 级抢占优先级，0 最高，15 最低）。
2. **USART6 global interrupt**：使能，Preemption Priority = `5`。
3. **SW2 外部中断（PE11）**：
   - 在 Pinout 视图中点击 PE11，将其模式设置为 **`GPIO_EXTI11`**。此时 CubeMX 通常会自动将 GPIO 模式设为 `External Interrupt Mode with Falling edge trigger detection`。
   - 在左侧 **`System Core` → `GPIO`** 中选中 PE11，确认 **`GPIO Pull-up/Pull-down`** 设置为 **`Pull-up`**。上拉电阻用于在按键未按下时将引脚稳定在高电平，确保下降沿触发可靠，避免浮空引入的误中断。
   - 在 NVIC 面板中使能 `EXTI line[15:10] interrupts`，Preemption Priority 设为 `6`。
4. **IWDG（独立看门狗）**：
   - 位置：`System Core` → `IWDG`。**不进入 NVIC 配置**，因为 IWDG 超时直接触发硬件复位，不产生可屏蔽中断。
   - 勾选 `Activated`。
   - **IWDG counter clock prescaler**：`32`。
   - **IWDG down-counter reload value**：`999`。
   - 超时验算：LSI 典型频率约 32 kHz，32 kHz / 32 = 1 kHz 计数频率，1000 个计数 = **1.0 s** 超时。

### 4.6 工程生成设置

1. **Project Manager → Project**：
   - Toolchain / IDE：`Makefile`。
   - Application Structure：`Advanced`（或保持默认，确保 `Core/Src` 与 `Core/Inc` 分离）。
2. **Project Manager → Code Generator**：
   - 勾选 `Generate peripheral initialization as a pair of .c/.h files per peripheral`。此项使每个外设的 `MX_xxx_Init()` 独立成文件，便于后续将 `App/` 层与 CubeMX 生成代码解耦。
   - 勾选 `Keep User Code when re-generating`。
3. **外设时钟路径就绪确认**：STM32CubeMX 6.18 中不存在独立的“外设时钟生成”开关。等效的保证方式是：在 4.1 和 4.2 节中已完成所有目标外设（RTC、I2C1、USART1、USART6、TIM4）的激活，并在 4.4 节中将 TIM6 指定为 Timebase Source。完成上述激活后，Clock Configuration 页面中这些外设的时钟路径与 MUX 即自动解除灰色状态，无需额外操作。

### 4.7 配置顺序的因果链

上述步骤的依赖关系为：

**4.1 引脚模式声明 → 4.2 外设参数 → 4.3 RTC 激活与时钟树 → 4.4 时基分离 → 4.5 中断与 IWDG → 4.6 工程生成**

跳过 4.1 直接进入 4.3 会导致 RTC MUX 灰色；在 4.4 中保留 SysTick 作为 HAL 时基会使 FreeRTOS 启动后 `HAL_Delay()` 永久阻塞；若 TIM6 中断优先级未设为 0，HAL 超时机制可能在 FreeRTOS 临界区或高优先级上下文中失效；IWDG 若误入 NVIC 配置，不会产生任何效果。以上四点是 CubeMX 层面最容易遗漏且直接导致运行时故障的配置项。

## 5. 接口与用法

### 5.1 编译与工程依赖

工作区根目录下建立 PlatformIO 工程配置。`platformio.ini` 指定 `framework = stm32cube`。
工程编译时，CubeMX 生成的 `Makefile` 被 PlatformIO 接管。Makefile 的核心逻辑被保留在 `.pio/build` 的编译流水线中。

### 5.2 虚实切换接口

硬件驱动与应用层解耦。`Sensor_GetState` 接口根据全局标志位判定数据来源：
```c
void Sensor_GetState(SensorData_t *data) {
    if (is_sim_mode) {
        *data = sim_buffer;
    } else {
        MPU6050_Read(data);
    }
}
```
当 `Task_Slow` 成功解析一帧 ID 为 `0x01` 的报文时，`is_sim_mode` 标志置 1，并将物理量存入 `sim_buffer`。若上位机串口超时 1 秒，标志置 0，回退至真实 I2C 读取模式。

## 6. 目录结构

```plaintext
FlightCtrl_STM32/
├── Core/
│   ├── Inc/
│   └── Src/              # main.c, freertos.c, stm32f4xx_it.c (由 CubeMX 生成)
├── Drivers/              # HAL 库
├── Middlewares/          # FreeRTOS
├── App/                  # 纯 C 应用层，不依赖 CubeMX 生成
│   ├── control/
│   │   ├── pid.c/.h      # PID 算法
│   │   └── mixer.c/.h    # 混控矩阵分配
│   ├── protocol/
│   │   └── uart_proto.c/.h # 报文解析状态机与发送
│   ├── drivers/
│   │   ├── mpu6050.c/.h  # I2C 读传感器
│   │   └── motor.c/.h    # PWM 输出封装
│   └── config/
│       └── vehicle_cfg.h # 物理参数宏定义
├── Makefile              # CubeMX 导出
├── platformio.ini        # PlatformIO 编译凭据
└── .clang-format         # C 代码格式化规范
```

## 7. 步骤与里程碑

| 里程碑 | 内容           | 验收标准                                                                            |
| :----- | :------------- | :---------------------------------------------------------------------------------- |
| M0     | 工程骨架与调度 | CubeMX 配置完毕，PlatformIO 编译无报错。FreeRTOS 启动，LED1 以 1Hz 闪烁。           |
| M1     | 通信与驱动     | UART6 回环测试通过，校验异或正确。I2C 成功读出 MPU6050 的 WHO_AM_I 寄存器 (0x68)。  |
| M2     | 控制算法与仿真 | 上位机与下位机联调，输出 PWM 与 Gazebo 升力映射正确。四旋翼能在仿真中起降。         |
| M3     | 鲁棒性与附加项 | 串口超时判定生效，LED 切换至异常闪烁。按下 SW2 后看门狗触发复位，重启计数打印正确。 |

## 8. 风险与备选方案

1.  **虚实切换频繁抖动**：若仿真下发的报文丢包率过高，导致 `is_sim_mode` 在 1 秒边缘反复切换，可在切换逻辑中加入滑动平均或状态机迟滞。
2.  **浮点运算耗时**：尽管 M4F 有 FPU，但大量浮点运算（如 PID、姿态矩阵）在 10ms 周期内可能占用过长的 CPU 时间。在 M2 阶段需用 GPIO 翻转法与示波器测量 `Task_Fast` 的执行时间，若接近 10ms 需优化计算逻辑或降低部分环节的运算频率。
