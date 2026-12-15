# 软件架构

本文件定义任务划分, 时间与内存预算, 故障处理, CubeMX 配置原则与构建依赖边界. 模型与公式见 [设计文档](design.md), 引脚与电平见 [硬件与引脚定义](hardware.md), 协议见 [通信协议](protocol.md).

## 1. 任务划分

| 任务 | 优先级 | 周期 | 职责 |
| --- | --- | --- | --- |
| `Task_Control` | 6 | 5 ms, 可配 10 ms | 喂狗, 读 MPU6050, 姿态估计, 飞行状态机, 串级 PID, 混控, 写 PWM, 快循环计数, 发 `0x02` |
| `Task_Comm` | 5 | 1 ms | 排空 DMA 环形缓冲, 运行协议状态机, 更新传感器与设定快照, 接收计数 |
| `Task_Status` | 3 | 50 ms | 按键扫描与消抖, LED 1 Hz/2 Hz, 慢循环 100 ms 分频, 发 `0x04`, 通信状态 |
| `Task_Log` | 2 | 1 s | 启动横幅, 5 s 汇总, 按键, LED 与状态事件 |
| `defaultTask` | 3 | - | CubeMX 生成, 空转, 不承载业务 |

优先级数值对应 CMSIS-RTOS v1 的 `osPriority` 语义, 数值越大优先级越高. `configMAX_PRIORITIES = 7`, 故应用任务最高取 6 \[6\]\[7\]. CubeMX 生成的 `defaultTask` 无法删除, 保持空转; `Task_Control`, `Task_Comm`, `Task_Status`, `Task_Log` 四个应用任务在 `USER CODE` 中创建.

快循环默认 5 ms, 在 `app_config.h` 中可配置为 5 ms 或 10 ms. 5 ms 用于 200 Hz 姿态控制, 10 ms 用于降低负载或兼容较低带宽的执行器. 慢循环由 50 ms 任务每 2 次执行 1 次, 得到 100 ms 周期; 选择 50 ms 而非 100 ms 的原因是 LED 异常半周期 250 ms 不能被 100 ms 整除.

计数器 `app_counters` 保存快循环, 慢循环, 秒循环, 发送与接收计数, 每个字段为 `uint16_t`, 按 $(x+1)\bmod 10000$ 回绕到 0-9999. `Task_Control`, `Task_Status`, `Task_Log` 与 `Task_Comm` 分别递增对应计数值, 读取时复制快照.

所有周期任务使用 `vTaskDelayUntil` 固定周期, 在 `FreeRTOSConfig.h` 的 USER CODE 区启用 `INCLUDE_vTaskDelayUntil`. `Task_Control` 的 5 ms 周期不再累加 I2C 读取与计算耗时.

## 2. 数据流

```text
Gazebo 物理步进 1 ms
    -> 0x01 IMU 帧 200 Hz, 0x05 位姿帧 200 Hz, 0x06 姿态帧 200 Hz
       -> USART6 DMA -> Task_Comm -> 传感器/位姿/姿态快照
    -> 0x03 设定帧 200 Hz -> USART6 DMA -> Task_Comm -> 设定与命令快照
Task_Control 200 Hz
    -> 读取快照或 I2C -> 姿态估计 -> 状态机 -> PID -> 混控 -> TIM4 CCR
    -> 0x02 遥测 200 Hz -> USART6 DMA -> Gazebo 执行器
Task_Status 50 ms
    -> 按键扫描 -> 事件队列
    -> 慢循环分频 100 ms -> 0x04 状态帧 10 Hz -> USART6 DMA
Task_Log 1 s
    -> 5 s 分频 -> USART1 汇总; 事件到达时立即输出
```

`0x02` 与 `0x04` 共用 USART6 发送通道. 发送方只向 4 帧队列提交完整帧, 由 `Task_Comm` 的 `UartProtocol_ProcessTx` 单一出口串行启动 DMA, 避免两个任务同时写 `huart6` 与发送缓冲. 队列深度 4, 单帧 20 字节, 总计 80 字节.

传感器与设定快照在 `UartProtocol_GetSensor` 与 `UartProtocol_GetSetpoint` 中使用临界区整体复制; 写入方 `dispatch_frame` 同样在临界区内更新, 避免 `Task_Control` 读取时被 `Task_Comm` 写入撕裂. 结构体小于 32 字节, 临界区长度远小于 5 ms 控制周期.

接收解析状态机由静态函数指针表 `rx_state_handler_table[RX_STATE_COUNT]` 分派 `RX_HEAD1`, `RX_HEAD2`, `RX_LEN`, `RX_BODY`, `RX_CHECKSUM` 五个状态处理函数; `rx_byte` 按当前 `rx_state` 查表调用, 各处理函数读取一个字节并更新状态与解析缓冲. 该结构与飞行状态机的 `state_handler_table` 一致, 避免在单个函数内集中书写状态分支.

## 3. 时间预算

| 环节 | 预测耗时 | 依据 |
| --- | --- | --- |
| I2C 读取 14 字节 @400 kHz | 0.45 ms | 约 180 bit / 400 kHz |
| 姿态估计 | 0.05 ms | 浮点运算约 8000 周期 @168 MHz |
| 状态机与 PID, 混控 | 0.10 ms | 浮点与分支运算约 16000 周期 @168 MHz |
| UART 解析每帧 | 0.02 ms | 20 字节状态机 |
| 按键扫描与消抖 | 0.02 ms | 3 个 GPIO 读取与计数 |
| 计数器快照 | 0.01 ms | 5 个 16 位复制 |
| 控制任务合计 | < 1 ms | 占 5 ms 周期 20% |

`Task_Log` 的 USART1 汇总行为阻塞发送, 115200 bps 下约 150 字节约 13 ms, 只发生在最低优先级任务, 不进入控制周期. `0x04` 由 `Task_Status` 提交到发送队列, 提交耗时小于 0.01 ms.

表中为预测值, 实测方法见 [实验文档](experiments.md).

## 4. 内存预算

| 项目 | 预算 |
| --- | --- |
| FreeRTOS 堆 `configTOTAL_HEAP_SIZE` | 15360 B [8] |
| `Task_Control` 栈 | 2048 B |
| `Task_Comm` 栈 | 768 B |
| `Task_Status` 栈 | 512 B |
| `defaultTask` 栈 | 512 B |
| `Task_Log` 栈 | 1024 B |
| TCB, 队列, 环形缓冲 | < 2048 B |
| 计数器, 事件队列, TX 队列 | < 512 B |
| 合计 | < 9 KB |

剩余堆用于日志缓冲与协议统计. 当前基线链接结果记录在 [实验文档](experiments.md).

## 5. 故障处理

故障矩阵:

| 故障 | 检测 | 保护动作 | flags |
| --- | --- | --- | --- |
| IMU I2C 断连或连续读失败 | 失败持续超过 20 ms | FAILSAFE, 四路 1000 | bit3 |
| 仿真传感器帧超时 | 100 ms 内无有效 `0x01` | 回退 I2C; I2C 也失败则 FAILSAFE | bit0, bit3 |
| 设定帧超时 | 100 ms 内无有效 `0x03` | FAILSAFE, 四路 1000 | bit1 |
| `Task_Comm` 失活 | 超过 20 ms 未更新心跳 | FAILSAFE | bit5 |
| `Task_Status` 失活 | 超过 200 ms 未更新心跳 | FAILSAFE | bit5 |
| 控制任务超时 | 单周期执行超过 4 ms | 下一周期 FAILSAFE, 累计超时次数; 持续超时停止喂狗并由 IWDG 复位 | bit5 |
| UART 校验错误, 环形缓冲溢出, 发送队列丢弃 | 统计量增加后 1 s 内保持 | FAILSAFE | bit7 |
| 混控饱和 | 任一电机推力越界 | 钳位, 置饱和标志, 不直接进入 FAILSAFE | bit2 |
| 标定无效 | `cal=0` | 禁止解锁, 保持 DISARMED | bit6 |
| 时钟, RTC, IWDG, PWM 自检失败 | 启动横幅字段为 0 | 禁止解锁, LED 2 Hz | 启动横幅 |
| 独立看门狗复位 | IWDG 超时 | 硬件复位, `rst=IWDG` | 启动横幅 |
| 欠压复位 | RCC 复位标志 | 记录 `rst=BOR`, 重启计数加一 | 启动横幅 |

SW2 按下后 `Task_Control` 停止喂狗, 1 s 后 IWDG 复位, 用于验证复位链路. 所有进入 FAILSAFE 的故障, 只有在故障清除且收到 `mode=4` 后回到 DISARMED.

### 5.1 独立看门狗

IWDG 由 LSI 驱动, 预分频 32, 重装值 999:

$$
t_{out} = \frac{(999+1)\times 32}{32000\ \text{Hz}} = 1.0\ \text{s}
$$

`Task_Control` 在每个周期末尾喂狗. SW2 (PE11) 下降沿触发 EXTI, 中断服务函数只置 `wdg_pause` 标志. 控制任务检测到该标志后停止喂狗, 用于验证复位链路.

IWDG 在 `MX_IWDG_Init()` 中即启动, 位于调度器启动之前. 启动到首个控制周期必须小于 1 s, 由启动时间预算保证.

### 5.2 重启计数

使用 RTC 备份寄存器 `RTC->BKP0R`. 启动时:

1. 使能 PWR 时钟与备份域写访问.
2. 读取 `BKP0R`, 加一后写回.
3. 关闭备份域写访问.
4. 通过 USART1 打印计数值.

备份域由 VBAT 维持. 无 VBAT 时, 计数在断电后丢失, 但可在复位与看门狗复位之间保持.

### 5.3 状态显示

LED1 正常以 1 Hz 方波翻转, 半周期 500 ms. 以下任一条件成立时切换为 2 Hz, 半周期 250 ms:

1. SW1 按下, 异常标志翻转.
2. 设定帧超时 100 ms.
3. 仿真模式下传感器帧超时 100 ms.
4. 实物模式下 I2C 连续读取失败超过 20 ms.

`Task_Status` 以 50 ms 周期运行, 使 250 ms 半周期可以整除. SW1 的异常标志保持到再次按下; 通信超时标志在有效帧恢复后自动清除.

### 5.4 按键与事件

1. SW2 (PE11) 使用 EXTI, M5 用于停止喂狗; SW1 与 SW3 由 `Task_Status` 每 50 ms 扫描.
2. `Task_Status` 每 50 ms 读取三个按键, 连续 2 次采样一致才确认新电平, 对应 100 ms 消抖.
3. 每次确认的按下与抬起在入队时记录 RTC 日期时间字段, 由 `Task_Log` 格式化输出时间戳与键名.
4. SW1 的按下事件翻转异常标志; SW2 的按下事件写入事件队列, 停狗动作在 M5 实现.

### 5.5 RTC 时间

1. RTC 由 LSE 32.768 kHz 驱动, 1 Hz 日历.
2. USART1 时间戳由 RTC 日期时间与亚秒寄存器拼接, 不依赖 FreeRTOS tick 的相位.
3. 首次上电在备份寄存器写入初始化标记; RTC 复位后的默认时间为 2000-01-01 00:00:00. 后续复位保留 RTC 时间, 不重新设置.
4. 重启计数使用 `RTC->BKP0R`, 时间初始化标记使用 `RTC->BKP1R`.

### 5.6 产品级约束

1. 上电自检: 时钟, I2C 与 MPU6050 `WHO_AM_I`, RTC, IWDG 与 TIM4 PWM. 启动横幅输出 `clk`, `rtc`, `iwdg`, `imu`, `cal`, `pwm` 与 `boot` 计数, 前六项 1 表示正常; 任一失败时禁止解锁, 保持四路 PWM 为 1000, LED 2 Hz.
2. 安全输出: 上电默认 DISARMED, 四路 PWM 为 1000; 非怠速输出仅在 TAKEOFF, HOVER, MANUAL, FORWARD, BACKWARD, TURN_LEFT_FORWARD, TURN_RIGHT_FORWARD, LAND 且设定帧有效时允许; DISARMED 接受 `mode=1` 进入起飞或 `mode=0` 进入速度模式, FAILSAFE 只接受故障清除后的 `mode=4` 回到 DISARMED.
3. 任务存活: `Task_Comm` 与 `Task_Status` 各自递增心跳计数, `Task_Control` 检查; `Task_Comm` 超过 20 ms 或 `Task_Status` 超过 200 ms 未更新时进入 FAILSAFE, LED 2 Hz, 置任务失活标志. `Task_Log` 不参与安全判定, `Task_Control` 自身由 IWDG 监控.
4. 故障计数: I2C 错误, 校验错误, 丢包, 发送队列丢弃与控制任务超时分别计数; 任务失活以 flags bit5 表示; 5 s 汇总输出, 重启清零.
5. 标定: 陀螺零偏带版本与校验值保存在非易失区; 校验失败时重新标定; 启动横幅输出标定状态.
6. 发送队列满时丢弃新帧并计数; USART1 事件日志限速, 5 s 汇总固定输出; 中断与定时任务不调用阻塞接口.
7. 启动横幅与 5 s 汇总包含固件版本与协议版本, 便于现场核对.

## 6. CubeMX 配置原则

本节只给因果依据与关键数值, 操作步骤见 [复现文档](reproduction.md), 引脚定义见 [硬件与引脚定义](hardware.md).

1. 时钟: HSE 8 MHz (PH0/PH1), LSE 32.768 kHz (PC14/PC15), PLLM=4, PLLN=168, PLLP=2, PLLQ=4 [9]. 验算: $8/4=2\ \text{MHz}$, $2\times168=336\ \text{MHz}$, $336/2=168\ \text{MHz}$. VCO 输入 2 MHz 处于推荐区间.
2. 总线: AHB /1, APB1 /4 (42 MHz, 定时器 84 MHz), APB2 /2 (84 MHz, 定时器 168 MHz).
3. TIM4: PSC=167, ARR=2499, 计数时钟 $84\ \text{MHz}/168=500\ \text{kHz}$, PWM 频率 $500\ \text{kHz}/2500=200\ \text{Hz}$. 四路输出为 PD12-PD15, 引至 J10-11/10/9/8. PD14/PD15 与 DCMI SCCB 复用, 使用 TIM4 时不得启用摄像头.
4. HAL 时基: 必须从 SysTick 改为 TIM6. FreeRTOS 独占 SysTick, 若 HAL 继续使用 SysTick, 调度器启动后 `HAL_Delay()` 与 HAL 超时不再递增.
5. TIM6 中断优先级: 取 15, 即最低可屏蔽优先级. 理由: HAL 时基只需单调递增, 允许被临界区短暂屏蔽; 若取 0, 该中断不可被 FreeRTOS 临界区屏蔽, 会抢占控制相关中断并增加抖动. HAL 超时误差上限为一次临界区长度, 远小于毫秒级超时.
6. USART6: 921600 bps, 使能 DMA 循环接收与 IDLE 中断. 921600 bps 下逐字节中断约 $9.2\times10^4$ 次/s, 占用 CPU 并易触发溢出, 故不采用逐字节中断. TX/RX 为 PC6/PC7, 引至 J3-9/10; 与 DCMI D0/D1 复用, 使用 USART6 时不得启用摄像头. 发送侧使用 4 帧队列, `0x02` 200 Hz 与 `0x04` 10 Hz 共用同一 DMA 出口.
7. USART6 DMA 映射: 接收 DMA2 Stream1 Channel5, 发送 DMA2 Stream6 Channel5. 该映射来自 RM0090 DMA 请求映射表 [2].
8. NVIC: 优先级分组 4 bit 抢占. USART6 与 DMA 中断优先级 5, 等于 `configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY`, 允许调用 FreeRTOS `FromISR` API [6]. EXTI 优先级 6, 不调用 FreeRTOS API.
9. I2C1: 400 kHz 快速模式, 引脚 PB6/PB7, 对应 J3-14 与 J3-5. PB8/PB9 固定连接板载 24C02, 不作外部传感器总线. PB6 与 CAN2_TX 复用, PB7 与 DCMI_VSYNC 复用, 使用 I2C1 时禁用 CAN2 与 DCMI; 模块需自带 4.7 kΩ 上拉. 接线见 [硬件与引脚定义](hardware.md#2-接线约束).
10. RTC: LSE 32.768 kHz (PC14/PC15), 异步预分频 127, 同步预分频 255, 得到 1 Hz 日历. 时间初始化由备份寄存器标记控制, 不在每次复位重设.
11. IWDG: 预分频 32, 重装 999, 超时 1.0 s. IWDG 不进入 NVIC.
12. FreeRTOS: CMSIS_V1, `TICK_RATE_HZ=1000`, `heap_4`, `configMAX_PRIORITIES=7`, 堆 15360 B.
13. SW1 与 SW3: 保持普通输入, 由 50 ms 扫描读取; SW2 使用 EXTI11. 当前 `.ioc` 与实现一致.

## 7. 构建与依赖边界

当前 PlatformIO 构建路径与 CubeMX 导出文件存在明确边界, 修改前必须确认:

1. `platformio.ini` 使用 `framework = stm32cube` 与 `src_dir = Core/Src`. HAL 与启动文件来自 PlatformIO 的 `framework-stm32cubef4` 包 [10], 当前版本 1.28.3 [11].
2. 仓库根目录的 `Drivers/`, `startup_stm32f407xx.s`, `STM32F407xx_FLASH.ld` 不参与 PlatformIO 构建, 只服务于 CubeMX 导出的 `Makefile`.
3. `Makefile` 当前不是构建入口. 若改用 `make`, 需另行验证链接脚本与硬浮点参数.
4. 修改 `Drivers/` 不会改变 PlatformIO 产物. 需要修改 HAL 时, 先确认框架包版本, 再决定是否切换构建路径.
5. `add_fpu_link_flags.py` 为 PlatformIO 注入硬浮点链接参数, 缺失时构建在 SConscript 阶段失败.

## 8. 现状与目标差异

1. SW2 的 EXTI 回调与看门狗暂停已实现; `rst=IWDG` 与重启计数已接入.
2. 串级 PID, 混控, 电机映射, 飞行状态机与新增平飞/转向状态已实现; 代码位于 `Core/Src/app/control/` 与 `Core/Src/app/drivers/motor.c`.
3. 遥测 `0x02` 已填入实际 PWM, `mode`, `flags` 与 `ctrl_time`; 悬停与飞行性能已由 HIL 验证, 方向状态主要由台架与直接协议注入验证.
4. 任务失活监控, 控制任务超时检测与通信错误标志已实现; 标志位见 [通信协议](protocol.md).
5. 上电自检覆盖时钟, RTC, IWDG, IMU `WHO_AM_I` 与 TIM4 PWM; 启动横幅输出各项状态.
6. `0x01` 三帧确认, 100 ms 回退 I2C, 设定超时与 I2C 失败进入 FAILSAFE 已实现; 新状态值 3-9 见 [通信协议](protocol.md).
7. 时钟安全系统 (CSS) 与 I2C 总线锁死的 9 时钟恢复尚未实现; 当前依赖启动自检与断电重启.
