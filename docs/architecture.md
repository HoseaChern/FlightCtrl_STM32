# 软件架构

本文件定义任务划分, 时间与内存预算, 故障处理, CubeMX 配置原则与构建依赖边界. 模型与公式见 [设计文档](design.md), 引脚与电平见 [硬件与引脚定义](hardware.md), 协议见 [通信协议](protocol.md).

## 1. 任务划分

| 任务 | 优先级 | 周期 | 职责 |
| --- | --- | --- | --- |
| `Task_Control` | 6 | 5 ms | 读传感器, 姿态估计, 串级 PID, 混控, 写 PWM, 发遥测, 喂狗 |
| `Task_Comm` | 5 | 1 ms | 排空 DMA 环形缓冲, 运行协议状态机, 更新传感器与设定快照 |
| `Task_Status` | 3 | 100 ms | LED, 通信状态, 丢包计数 |
| `Task_Log` | 2 | 1 s | USART1 文本日志 |
| `defaultTask` | 3 | - | CubeMX 生成, 空转, 不承载业务 |

优先级数值对应 CMSIS-RTOS v1 的 `osPriority` 语义, 数值越大优先级越高. `configMAX_PRIORITIES = 7`, 故应用任务最高取 6 \[6\]\[7\]. CubeMX 生成的 `defaultTask` 无法删除, 保持空转; `Task_Control`, `Task_Comm`, `Task_Status`, `Task_Log` 四个应用任务在 `USER CODE` 中创建.

## 2. 数据流

```text
Gazebo 物理步进 1 ms
    -> 0x01 传感器帧 200 Hz -> USART6 DMA -> Task_Comm -> 传感器快照
    -> 0x03 设定帧   200 Hz -> USART6 DMA -> Task_Comm -> 设定快照
Task_Control 200 Hz
    -> 读取快照或 I2C -> 姿态估计 -> PID -> 混控 -> TIM4 CCR
    -> 0x02 遥测 200 Hz -> USART6 DMA -> Gazebo 执行器
```

传感器与设定快照采用双缓冲加序号: 写方在临界区内更新序号与数据, 读方读取序号前后各一次, 两次一致才采用. 临界区长度小于 5 微秒.

## 3. 时间预算

| 环节 | 预测耗时 | 依据 |
| --- | --- | --- |
| I2C 读取 14 字节 @400 kHz | 0.45 ms | 约 180 bit / 400 kHz |
| 姿态估计 | 0.05 ms | 浮点运算约 8000 周期 @168 MHz |
| PID 与混控 | 0.05 ms | 浮点运算约 8000 周期 @168 MHz |
| UART 解析每帧 | 0.02 ms | 20 字节状态机 |
| 控制任务合计 | < 1 ms | 占 5 ms 周期 20% |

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
| 合计 | < 8 KB |

剩余堆用于后续日志缓冲与协议统计. 当前基线链接结果记录在 [实验文档](experiments.md).

## 5. 故障处理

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

LED1 正常以 1 Hz 翻转. 以下任一条件成立时切换为 2 Hz:

1. 设定帧超时.
2. 仿真模式下传感器帧超时.
3. 实物模式下 I2C 连续读取失败超过 20 ms.

## 6. CubeMX 配置原则

本节只给因果依据与关键数值, 操作步骤见 [复现文档](reproduction.md), 引脚定义见 [硬件与引脚定义](hardware.md).

1. 时钟: HSE 8 MHz (PH0/PH1), LSE 32.768 kHz (PC14/PC15), PLLM=4, PLLN=168, PLLP=2, PLLQ=4 [9]. 验算: $8/4=2\ \text{MHz}$, $2\times168=336\ \text{MHz}$, $336/2=168\ \text{MHz}$. VCO 输入 2 MHz 处于推荐区间.
2. 总线: AHB /1, APB1 /4 (42 MHz, 定时器 84 MHz), APB2 /2 (84 MHz, 定时器 168 MHz).
3. TIM4: PSC=167, ARR=2499, 计数时钟 $84\ \text{MHz}/168=500\ \text{kHz}$, PWM 频率 $500\ \text{kHz}/2500=200\ \text{Hz}$. 四路输出为 PD12-PD15, 引至 J10-11/10/9/8. PD14/PD15 与 DCMI SCCB 复用, 使用 TIM4 时不得启用摄像头.
4. HAL 时基: 必须从 SysTick 改为 TIM6. FreeRTOS 独占 SysTick, 若 HAL 继续使用 SysTick, 调度器启动后 `HAL_Delay()` 与 HAL 超时不再递增.
5. TIM6 中断优先级: 取 15, 即最低可屏蔽优先级. 理由: HAL 时基只需单调递增, 允许被临界区短暂屏蔽; 若取 0, 该中断不可被 FreeRTOS 临界区屏蔽, 会抢占控制相关中断并增加抖动. HAL 超时误差上限为一次临界区长度, 远小于毫秒级超时.
6. USART6: 921600 bps, 使能 DMA 循环接收与 IDLE 中断. 921600 bps 下逐字节中断约 $9.2\times10^4$ 次/s, 占用 CPU 并易触发溢出, 故不采用逐字节中断. TX/RX 为 PC6/PC7, 引至 J3-9/10; 与 DCMI D0/D1 复用, 使用 USART6 时不得启用摄像头.
7. USART6 DMA 映射: 接收 DMA2 Stream1 Channel5, 发送 DMA2 Stream6 Channel5. 该映射来自 RM0090 DMA 请求映射表 [2].
8. NVIC: 优先级分组 4 bit 抢占. USART6 与 DMA 中断优先级 5, 等于 `configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY`, 允许调用 FreeRTOS `FromISR` API [6]. EXTI 优先级 6, 不调用 FreeRTOS API.
9. I2C1: 400 kHz 快速模式, 引脚 PB6/PB7, 对应 J3-14 与 J3-5. PB8/PB9 固定连接板载 24C02, 不作外部传感器总线. PB6 与 CAN2_TX 复用, PB7 与 DCMI_VSYNC 复用, 使用 I2C1 时禁用 CAN2 与 DCMI; 模块需自带 4.7 kΩ 上拉. 接线见 [硬件与引脚定义](hardware.md#2-接线约束).
10. RTC: LSE 32.768 kHz (PC14/PC15), 异步预分频 127, 同步预分频 255, 得到 1 Hz 日历.
11. IWDG: 预分频 32, 重装 999, 超时 1.0 s. IWDG 不进入 NVIC.
12. FreeRTOS: CMSIS_V1, `TICK_RATE_HZ=1000`, `heap_4`, `configMAX_PRIORITIES=7`, 堆 15360 B.

## 7. 构建与依赖边界

当前 PlatformIO 构建路径与 CubeMX 导出文件存在明确边界, 修改前必须确认:

1. `platformio.ini` 使用 `framework = stm32cube` 与 `src_dir = Core/Src`. HAL 与启动文件来自 PlatformIO 的 `framework-stm32cubef4` 包 [10], 当前版本 1.28.3 [11].
2. 仓库根目录的 `Drivers/`, `startup_stm32f407xx.s`, `STM32F407xx_FLASH.ld` 不参与 PlatformIO 构建, 只服务于 CubeMX 导出的 `Makefile`.
3. `Makefile` 当前不是构建入口. 若改用 `make`, 需另行验证链接脚本与硬浮点参数.
4. 修改 `Drivers/` 不会改变 PlatformIO 产物. 需要修改 HAL 时, 先确认框架包版本, 再决定是否切换构建路径.
5. `add_fpu_link_flags.py` 为 PlatformIO 注入硬浮点链接参数, 缺失时构建在 SConscript 阶段失败.
