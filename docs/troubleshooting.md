# 故障排查

## 构建阶段

### `missing SConscript file 'add_fpu_link_flags.py'`

现象: `pio run` 在配置阶段失败, 输出 `*** missing SConscript file 'add_fpu_link_flags.py'`.

原因: `platformio.ini` 的 `extra_scripts` 引用了不存在的脚本.

处理: 确认仓库根目录存在 `add_fpu_link_flags.py`, 内容向 `LINKFLAGS` 追加 `-mfloat-abi=hard` 与 `-mfpu=fpv4-sp-d16`. 已在本仓库修复.

预防: 复制或移动工程时同步 `extra_scripts` 引用的脚本.

### 修改 `Drivers/` 后编译产物不变

现象: 修改 `Drivers/STM32F4xx_HAL_Driver/Src/` 中的文件, 重新编译后行为不变.

原因: PlatformIO 的 `framework = stm32cube` 使用框架包中的 HAL 源码, 仓库 `Drivers/` 不参与 `pio run` 构建.

处理: 确认是否需要修改 HAL. 需要时先统一构建路径, 或在应用层规避. 当前版本以框架包 1.28.3 为准.

### 硬浮点未生效

现象: 反汇编显示 `__aeabi_fadd` 等软浮点调用, 或控制任务耗时异常偏高.

原因: 链接参数缺少硬浮点 ABI, 或编译参数仍为 `-mfloat-abi=soft`.

处理: 检查 `platformio.ini` 的 `build_unflags` 与 `build_flags`, 以及 `add_fpu_link_flags.py` 是否被加载. 用 `readelf -A` 确认 ELF 属性包含 `Tag_ABI_VFP_args: VFP registers`.

## 运行阶段

### 调度器启动后 `HAL_Delay()` 永久阻塞

现象: 调用 `HAL_Delay()` 后程序停住, 看门狗复位.

原因: FreeRTOS 与 HAL 共用 SysTick. 调度器启动后 SysTick 由内核接管, `uwTick` 不再递增.

处理: 把 SYS 的 Timebase Source 改为 TIM6, 确认 `HAL_TIM_PeriodElapsedCallback()` 中调用 `HAL_IncTick()`. 当前 `.ioc` 已配置.

### 调整 TIM6 优先级为 0 后控制抖动增大

现象: 控制周期抖动变大, 或高优先级中断延迟增加.

原因: TIM6 优先级 0 使其不可被 FreeRTOS 临界区屏蔽, 会抢占控制相关中断.

处理: 恢复 TIM6 优先级为 15. HAL 时基只需单调递增, 允许被短暂屏蔽. 旧计划曾规定优先级 0, 该结论不成立, 已在本仓库修正.

### 上电后反复复位

现象: 程序运行不到 1 s 即复位, 重启计数持续增加.

原因: IWDG 在 `MX_IWDG_Init()` 中启动, 首个喂狗周期之前的初始化或阻塞超过 1 s.

处理: 用 GPIO 翻转测量启动到首个 `Task_Control` 的时间. 缩短启动日志, 移除阻塞延时, 或提高 IWDG 超时. 不得在中断中喂狗.

### 高波特率下串口丢字节

现象: USART6 接收偶发丢字节, `ORE` 标志置位, 校验错误增加.

原因: 921600 bps 下逐字节中断频率约 $9.2\times10^4$ 次/s, 中断延迟导致数据覆盖.

处理: 改用 DMA 循环接收加 IDLE 中断. 增大环形缓冲到至少 100 ms 数据量. 检查 DMA 中断优先级是否低于 USART6.

### USART1 无输出

现象: 固件已运行, 但 `pio device monitor` 收不到调试日志.

原因: USART1 经 SP3232 转换为 RS232 电平, 不是 USB 虚拟串口; 或 DB9 接线错误.

处理:

1. 确认使用 USB-RS232 转换器接 J6 DB9, 而不是 USB-TTL 直接接 MCU 引脚.
2. 确认 DB9-2 接转换器 RX, DB9-3 接转换器 TX, DB9-5 共地.
3. 确认波特率 115200, 8N1.
4. 用示波器测 J6-2 是否有 RS232 波形. 若无, 查 PA9 到 SP3232 T1IN 的连线.

### `ttyUSB` 编号互换

现象: 重新插拔串口转换器后, 同一适配器的设备号在 `ttyUSB0` 与 `ttyUSB1` 之间变化, 原采集命令读到错误数据或空文件.

原因: Linux 按枚举顺序分配 `ttyUSB` 编号, 编号不绑定设备身份.

处理: 使用 `python3 tools/serial_ports.py log` 与 `python3 tools/serial_ports.py hil` 取得设备路径; 前者按 VID:PID `0403:6001` 选择 USART1 的 FTDI 适配器, 后者按 `10c4:ea60` 选择 USART6 的 CP210x 适配器. 复现文档第 0 节已用该方式导出 `DEV_LOG` 与 `DEV_HIL`.

### 烧录后首个启动横幅 `rst=IWDG`

现象: `pio run -t upload` 后第一次启动横幅显示 `rst=IWDG`, 随后手动 RESET 显示 `rst=PIN`.

原因: J-Link 烧录流程在复位后暂停内核, 旧固件的 IWDG 在暂停期间超时并复位, 复位标志被新固件读到.

处理: 把烧录后的首条横幅视为调试器副作用, 以手动 RESET 或断电上电后的横幅作为实验起点.

### J-Link 暂停后 `[STAT]` 的 `us=0`

现象: 用 J-Link 暂停/检查目标后再运行, `[STAT]` 的 `us` 变为 0, 但 `ierr=0` 且六轴数据正常.

原因: `us` 由 DWT 周期计数器差值计算, 调试器暂停会破坏计数器连续性.

处理: 按一次 RESET 恢复; 不以调试器暂停后的 `us` 判定 I2C 读取耗时.

### 采集与 J-Link 上传并发时出现重复碎片

现象: 采集文件中出现大量相同的尾字节, 如 `90\r\n` 或 `=390\r\n` 重复数千行, 正常日志只偶尔出现.

原因: J-Link 烧录/复位与串口采集并发执行时, USB 枚举与供电扰动使 FT232 重复返回同一段缓冲; 旧版 `tools/serial_capture.py` 的 `readline()` 循环会放大该现象. USART1 链路与固件本身无异常.

处理:

1. 先完成 `pio run -t upload`, 再启动采集.
2. 需要抓启动横幅时, 采集开始后按 NRST 或断电上电, 不与烧录并发.
3. 使用当前 `tools/serial_capture.py`; 旧版日志不归档, 重新采集.
4. 用 USART6 协议检查确认固件仍在正常输出.

修复后 8 s 采集只出现完整日志行, 无重复碎片. 若在采集窗口内断电上电, FT232 仍可能在首行产生重复片段; 统计时只取其后完整行, 或在启动完成后重新采集.

### I2C 读取 NACK 或总线锁死

现象: `HAL_I2C_Mem_Read()` 返回 `HAL_ERROR`, 或 SDA 持续低电平.

原因: 上拉缺失, 地址错误, 供电不足, 引脚方案与接线不一致, 或从机在传输中复位导致总线状态机失步.

处理:

1. 确认 I2C1 使用 PB6/PB7, 对应 J3-14 与 J3-5, 与 `.ioc` 一致; PB8/PB9 固定连接板载 24C02, 不引出.
2. PB6 与 CAN2_TX 复用, PB7 与 DCMI_VSYNC 复用; 使用 I2C1 时不得启用 CAN2 与 DCMI.
3. MPU6050 模块需自带上拉; 固件另外启用 PB6/PB7 内部上拉, 模块完全断开时总线仍保持空闲.
4. 确认 MPU6050 地址为 `0x68`, 24C02 地址为 `0x50`, 两者不冲突.
5. 读 `WHO_AM_I` (`0x75`) 验证链路.
6. 总线锁死时先断电重启. 软件恢复需关闭 I2C, 配置 SCL 为推挽输出发送 9 个时钟脉冲, 再重新初始化, 当前版本未实现.

### MPU6050 断开后启动复位循环

现象: 断开 MPU6050 后, USART1 无启动横幅, USART6 无 telemetry, 板卡约 1 s 复位一次.

原因: PB6/PB7 的 I2C 上拉由 MPU6050 模块提供. 模块完全断开后总线浮空, `HAL_I2C_Mem_Read` 在调度器启动前阻塞超过 IWDG 超时, 系统在 `MPU6050_Init` 内反复复位.

处理:

1. 固件在 `App_TasksInit` 中启用 PB6/PB7 内部上拉, 模块完全断开时总线保持空闲, I2C 访问快速返回 NACK.
2. 上电自检: 开发板断电, 拔掉 MPU6050 全部四根线, 再上电. 预期 `0x04` 的 `status_flags=0x58`, `ierr` 与 `fast` 相等.
3. 运行期断开: 上电后再拔线只置 bit3, 得到 `0x08`; 该结果不能替代上电自检.
4. 若仍复位, 在 `MPU6050_Init` 前后加启动标记定位阻塞点.

### HardFault 或随机重启

现象: 进入 `HardFault_Handler`, 或栈溢出钩子触发.

原因: 任务栈不足, 中断中调用阻塞 API, 或数组越界.

处理:

1. 打开 `configCHECK_FOR_STACK_OVERFLOW=2` 与 `configUSE_MALLOC_FAILED_HOOK=1`.
2. 打印各任务 `uxTaskGetStackHighWaterMark()`.
3. 检查中断服务函数是否只调用 `FromISR` 版本 API.
4. 用 `configASSERT` 定位优先级或临界区错误.

### FreeRTOS 堆分配失败

现象: `pvPortMalloc()` 返回空, 任务创建失败.

原因: `configTOTAL_HEAP_SIZE` 为 15360 B, 任务栈与队列总和超限.

处理: 按 [软件架构 4 节](architecture.md#4-内存预算) 核对预算, 减小栈或队列, 或提高堆大小并重新评估 RAM.

## 工程阶段

### CubeMX 重新生成后应用代码丢失

现象: `main.c` 或 `freertos.c` 中的自定义代码消失.

原因: 代码写在了非 USER CODE 区域, 或未勾选 `Keep User Code when re-generating`.

处理: 应用代码放在 `Core/Src/app/` 与 `Core/Inc/app/`. 生成前提交, 生成后 `git diff` 检查.

### J-Link 烧录失败

现象: `pio run -t upload` 报无法连接目标.

原因: 调试器被占用, 目标未供电, 或接口速率过高.

处理: 关闭其他调试会话, 确认 SWDIO/SWCLK 与 GND 连接, 降低 `upload_speed`, 检查 `pio device list`.

### `markdownlint-cli2` 报错

现象: 提交前检查出现列表符号, 表格空行或围栏空行错误.

处理: 按输出行号修正. 表格对齐由编辑器扩展处理, 不纳入检查. 命令见 [复现文档 9 节](reproduction.md#9-静态检查).
