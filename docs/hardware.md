# 硬件与引脚定义

本文件只列当前 CubeMX 工程实际配置的项目引脚. 电源, 晶振, SWD, BOOT, 板载未使用外设不在此表. 原理图为浩普电子 STM32F407VET6 开发板, 图页 `407VET6-8720.Sch`, 2022-05-07, SHA-256 `fb7ed0fd455fd1049b963153702bc6dc516475c9668d7a33051568124bf5099f`.

## 1. 当前管脚设定

| 功能 | 引脚 | CubeMX 模式 | 电气与连接 | 备注 |
| --- | --- | --- | --- | --- |
| USART1 TX | PA9 | Asynchronous | RS232, 经 SP3232 到 J6-2 | 调试日志, 115200 |
| USART1 RX | PA10 | Asynchronous | RS232, 经 SP3232 到 J6-3 | 调试日志, 115200 |
| USART6 TX | PC6 | Asynchronous | 3.3 V TTL, J3-9 | 仿真链路, 921600; 与 DCMI_D0 复用 |
| USART6 RX | PC7 | Asynchronous | 3.3 V TTL, J3-10 | 仿真链路, 921600; 与 DCMI_D1 复用 |
| I2C1 SCL | PB6 | I2C Fast Mode | 开漏, 3.3 V, 外部上拉, J3-14 | 400 kHz; 接 MPU6050 模块 |
| I2C1 SDA | PB7 | I2C Fast Mode | 开漏, 3.3 V, 外部上拉, J3-5 | 400 kHz; 接 MPU6050 模块 |
| TIM4 CH1 | PD12 | PWM Generation CH1 | 3.3 V PWM, J10-11 | 200 Hz, 1000-2000 µs, 电机 1 |
| TIM4 CH2 | PD13 | PWM Generation CH2 | 3.3 V PWM, J10-10 | 200 Hz, 1000-2000 µs, 电机 2 |
| TIM4 CH3 | PD14 | PWM Generation CH3 | 3.3 V PWM, J10-9 | 200 Hz; 与 DCMI_SCL 复用, 电机 3 |
| TIM4 CH4 | PD15 | PWM Generation CH4 | 3.3 V PWM, J10-8 | 200 Hz; 与 DCMI_SDA 复用, 电机 4 |
| SW1 | PE10 | GPIO_Input, Pull-up | 按键到 GND, 外部 10 kΩ 上拉 | 低有效 |
| SW2 | PE11 | GPIO_EXTI11, Falling | 按键到 GND, 外部 10 kΩ 上拉 | 低有效; 看门狗暂停 |
| SW3 | PE12 | GPIO_Input, Pull-up | 按键到 GND, 外部 10 kΩ 上拉 | 低有效 |
| LED1 | PE13 | GPIO_Output | 低电平点亮, 1 kΩ 到 3.3 V | 初始高电平为灭 |
| LED2 | PE14 | GPIO_Output | 低电平点亮, 1 kΩ 到 3.3 V | 初始高电平为灭 |
| LED3 | PE15 | GPIO_Output | 低电平点亮, 1 kΩ 到 3.3 V | 初始高电平为灭 |

SW1 用于异常显示, 由 `Task_Status` 每 50 ms 扫描; SW2 使用 EXTI11, 用于停止喂狗; SW3 由 50 ms 扫描. 当前 `.ioc` 与实现一致.

## 2. 接线约束

1. USART1 为 RS232 电平, 必须经 USB-RS232 转换器接 J6 的 2/3/5 脚, 不能直接接 3.3 V TTL.
2. USART6 为 3.3 V TTL, 接 J3-9/10. PC6/PC7 与 DCMI D0/D1 复用, 使用 USART6 时禁用摄像头.
3. 板载 24C02 固定占用 PB8/PB9, 不引出到 J3/J10, 不作为外部传感器总线.
4. I2C1 使用 J3-14 (PB6 SCL) 与 J3-5 (PB7 SDA). PB6 同时是 CAN2_TX, PB7 同时是 DCMI_VSYNC; 使用 I2C1 时必须禁用 CAN2 与 DCMI. 模块必须自带 SCL/SDA 上拉, 典型 4.7 kΩ. 固件额外启用 PB6/PB7 内部上拉, 用于模块断开时保持总线空闲, 不作为 400 kHz 的主上拉.
5. TIM4 使用 PD12-PD15. PD14/PD15 与 DCMI SCCB 复用, 使用 TIM4 时禁用摄像头.
6. LED 与按键均为低有效. 按键外部已有 10 kΩ 上拉, 内部上拉可保留.

## 3. MPU6050 接线

| MPU6050 | 开发板 |
| --- | --- |
| VCC | 3.3 V |
| GND | GND |
| SCL | PB6, J3-14 |
| SDA | PB7, J3-5 |
| AD0 | GND |

MPU6050 地址为 `0x68`, 板载 24C02 固定在 PB8/PB9, 不参与本总线. 模块不得接 5 V 供电.

## 4. 原理图来源

| 项 | 值 |
| --- | --- |
| 文件 | `浩普电子_STM32F407VET6原理图.pdf` |
| 图页 | `407VET6-8720.Sch` |
| 日期 | 2022-05-07 |
| 页数 | 1 |
| SHA-256 | `fb7ed0fd455fd1049b963153702bc6dc516475c9668d7a33051568124bf5099f` |
| 核对日期 | 2026-12-11 |
