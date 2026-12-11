# 硬件与引脚定义

本文件以浩普电子 STM32F407VET6 开发板原理图为唯一依据 [13], 定义本项目涉及的电源, 时钟, 调试接口, 外设引脚与接插件. 固件配置与原理图不一致时, 以本文件记录差异, 并在 `docs/architecture.md` 给出处理结论.

原理图来源:

| 项 | 值 |
| --- | --- |
| 文件名 | `浩普电子_STM32F407VET6原理图.pdf` |
| 图页标题 | `407VET6-8720.Sch` |
| 图页日期 | 2022-05-07 |
| 页数 | 1 |
| SHA-256 | `fb7ed0fd455fd1049b963153702bc6dc516475c9668d7a33051568124bf5099f` |
| 核对日期 | 2026-12-11 |

## 1. 板卡概述

| 项 | 配置 |
| --- | --- |
| MCU | STM32F407VET6, LQFP100 |
| 主晶振 | 8 MHz, 接 OSC_IN / OSC_OUT |
| RTC 晶振 | 32.768 kHz, 接 PC14 / PC15 |
| 供电 | 5 V 输入, AMS1117-3.3 生成 3.3 V; VBAT 可由纽扣电池维持 |
| 调试 | 20 针 JTAG 接口, 支持 SWD |
| 串口 | USART1 经 SP3232 转 RS232 (DB9); USART6 为 3.3 V TTL, 引至 J3 |
| 板载外设 | W25Q128 SPI Flash, 24C02 EEPROM, LAN8720 以太网, SD 卡, USB, CAN, RS485, NRF24L01 座, DS18B20 座 |
| 板载传感器 | 无 MPU6050, 需外接 |

### 1.1 项目引脚分配

本表只列本项目使用的引脚. 完整 100 脚网络名见第 3 节, 接插件引脚见第 4 节.

| 功能 | MCU 引脚 | 方向 | 电平/电气 | 连接器/网络 | 备注 |
| --- | --- | --- | --- | --- | --- |
| SWDIO | PA13 | 双向 | 3.3 V | J1-7 | 调试与烧录 |
| SWCLK | PA14 | 输入 | 3.3 V | J1-9 | 调试与烧录 |
| USART1 TX | PA9 | 输出 | RS232, 经 SP3232 | J6-2 | 调试日志, 115200 |
| USART1 RX | PA10 | 输入 | RS232, 经 SP3232 | J6-3 | 调试日志, 115200 |
| USART6 TX | PC6 | 输出 | 3.3 V TTL | J3-9 | 仿真链路, 921600; 与 DCMI_D0 复用 |
| USART6 RX | PC7 | 输入 | 3.3 V TTL | J3-10 | 仿真链路, 921600; 与 DCMI_D1 复用 |
| I2C1 SCL | PB8 | 开漏 | 3.3 V, 4.7 kΩ 上拉 | U2-6 | 24C02 与 MPU6050 共用 |
| I2C1 SDA | PB9 | 开漏 | 3.3 V, 4.7 kΩ 上拉 | U2-5 | 24C02 与 MPU6050 共用 |
| TIM4 CH1 | PD12 | 输出 | 3.3 V PWM | J10-11 | 电机 1 |
| TIM4 CH2 | PD13 | 输出 | 3.3 V PWM | J10-10 | 电机 2 |
| TIM4 CH3 | PD14 | 输出 | 3.3 V PWM | J10-9 | 电机 3; 与 DCMI_SCL 复用 |
| TIM4 CH4 | PD15 | 输出 | 3.3 V PWM | J10-8 | 电机 4; 与 DCMI_SDA 复用 |
| SW1 | PE10 | 输入 | 低有效, 10 kΩ 上拉 | - | 按键 |
| SW2 | PE11 | 输入 | 低有效, 10 kΩ 上拉 | - | EXTI 下降沿, 看门狗暂停 |
| SW3 | PE12 | 输入 | 低有效, 10 kΩ 上拉 | - | 按键 |
| LED1 | PE13 | 输出 | 低电平点亮, 1 kΩ 到 3.3 V | - | 状态指示 |
| LED2 | PE14 | 输出 | 低电平点亮, 1 kΩ 到 3.3 V | - | 备用 |
| LED3 | PE15 | 输出 | 低电平点亮, 1 kΩ 到 3.3 V | - | 备用 |
| HSE | PH0 / PH1 | 模拟 | 8 MHz 晶振 | JT2 | 主时钟 |
| LSE | PC14 / PC15 | 模拟 | 32.768 kHz 晶振 | JT3 | RTC |
| BOOT0 | 94 | 输入 | 10 kΩ 下拉, 开关 SW4 | - | 默认 Flash 启动 |
| NRST | 14 | 输入 | 10 kΩ 上拉, 低有效 | J1-13 | 复位 |

### 1.2 外设参数

| 外设 | 参数 | 说明 |
| --- | --- | --- |
| USART1 | 115200, 8N1 | RS232 调试日志 |
| USART6 | 921600, 8N1 | 20 字节定长帧, 200 Hz |
| I2C1 | 400 kHz, 7 位地址 | MPU6050 `0x68`, 24C02 `0x50` |
| TIM4 | 200 Hz, 1000-2000 µs | PSC=167, ARR=2499, CCR=500-1000 |
| IWDG | 1.0 s | LSI 32 kHz, 预分频 32, 重装 999 |
| RTC | LSE 32.768 kHz | 异步 127, 同步 255 |
| HAL 时基 | TIM6 | 优先级 15 |

## 2. 电源, 时钟与复位

| 网络 | 引脚 | 说明 |
| --- | --- | --- |
| VDD | 11, 19, 28, 50, 75, 100 | 3.3 V 数字电源 |
| VSS | 18, 27, 74, 99 | 数字地 |
| VDDA | 22 | 模拟电源, 经 L1 10 µH 与 3.3 V 相连 |
| VREF+ | 21 | 接 VDDA, 当前不使用 ADC |
| VSSA | 20 | 模拟地 |
| VBAT | 6 | 纽扣电池 CN2, 维持 RTC 与备份寄存器 |
| VCAP1 | 49 | 内核稳压电容, 0.1 µF 对地 |
| VCAP2 | 73 | 内核稳压电容, 0.1 µF 对地 |
| OSC_IN / OSC_OUT | 12 / 13 | 8 MHz 晶振 JT2, 22 pF 负载电容 |
| OSC32_IN / OSC32_OUT | 8 / 9 | 32.768 kHz 晶振 JT3, 10 pF 负载电容 |
| NRST | 14 | 复位, 10 kΩ 上拉, 低有效 |
| BOOT0 | 94 | 拨码开关 SW4, 10 kΩ 下拉; 默认从 Flash 启动 |
| BOOT1 | 37 | PB2, 仅 BOOT0=1 时参与启动模式选择 |

## 3. MCU 引脚定义

表中"原理图网络"为图页上的网络名. "本项目用途"为空表示当前固件未使用.

### 3.1 端口 A 与端口 B

| 引脚 | 端口 | 原理图网络 | 本项目用途 |
| --- | --- | --- | --- |
| 23 | PA0 | PA0-WKUP | J10-6, 未使用 |
| 24 | PA1 | PA1-RMII-RX-CLK | 以太网 REF_CLK, 未使用 |
| 25 | PA2 | PA2-RMII-MDIO | 以太网 MDIO, 未使用 |
| 26 | PA3 | PA3 | J10-5, 未使用 |
| 29 | PA4 | PA4-DCMI-HSYNC | 摄像头 HSYNC, J3-6, 未使用 |
| 30 | PA5 | PA5 | J3-8, 未使用 |
| 31 | PA6 | PA6-DCMI-PIXCK | 摄像头 PIXCLK, J3-7, 未使用 |
| 32 | PA7 | PA7-RMII-CRX-DV | 以太网 CRS_DV, 未使用 |
| 67 | PA8 | PA8-ETH-RESET | 以太网复位, 未使用 |
| 68 | PA9 | PA9-USART1-TX | USART1 TX, 经 SP3232 到 DB9-2 |
| 69 | PA10 | PA10-USART1-RX | USART1 RX, 经 SP3232 到 DB9-3 |
| 70 | PA11 | PA11-USB-DM | USB 设备 D-, J4-2 |
| 71 | PA12 | PA12-USB-DP | USB 设备 D+, J4-3 |
| 72 | PA13 | PA13-JTMS/SWDIO | SWDIO, J1-7 |
| 76 | PA14 | PA14-JTCK/SWCLK | SWCLK, J1-9 |
| 77 | PA15 | PA15-JTDI | JTAG, J1-5 |
| 35 | PB0 | PB0 | J3-3, 未使用 |
| 36 | PB1 | PB1-DQ | DS18B20 数据, J3-4, J8-2 |
| 37 | PB2 | PB2/BOOT1 | BOOT1, 默认浮空 |
| 89 | PB3 | PB3-JTDO | JTAG, J1-11 |
| 90 | PB4 | PB4-JNTRST | JTAG, J1-3 |
| 91 | PB5 | PB5-CAN2-RX | CAN2 接收, 未使用 |
| 92 | PB6 | PB6-CAN2-TX | CAN2 发送, J3-14; 方案 B 时复用为 I2C1 SCL |
| 93 | PB7 | PB7-DCMI-VSYNC | 摄像头 VSYNC, J3-5; 方案 B 时复用为 I2C1 SDA |
| 95 | PB8 | PB8-I2C1-SCL | 板载 I2C1 SCL, 24C02 U2-6, 4.7 kΩ 上拉 |
| 96 | PB9 | PB9-I2C1-SDA | 板载 I2C1 SDA, 24C02 U2-5, 4.7 kΩ 上拉 |
| 47 | PB10 | PB10-SPI2-SCK | SPI2 SCK, W25Q128 与 NRF24L01 |
| 48 | PB11 | PB11-RMII-TXEN | 以太网 TXEN, 未使用 |
| 51 | PB12 | PB12-RMII-TXD0 | 以太网 TXD0, 未使用 |
| 52 | PB13 | PB13-RMII-TXD1 | 以太网 TXD1, 未使用 |
| 53 | PB14 | PB14-DM | USB 主机 D-, J7-2 |
| 54 | PB15 | PB15-DP | USB 主机 D+, J7-3 |

### 3.2 端口 C 与端口 D

| 引脚 | 端口 | 原理图网络 | 本项目用途 |
| --- | --- | --- | --- |
| 15 | PC0 | PC0 | J10-4, 未使用 |
| 16 | PC1 | PC1-RMII-MDC | 以太网 MDC, 未使用 |
| 17 | PC2 | PC2-SPI2-MISO | SPI2 MISO, W25Q128 与 NRF24L01 |
| 18 | PC3 | PC3-SPI2-MOSI | SPI2 MOSI, W25Q128 与 NRF24L01 |
| 33 | PC4 | PC4-RMII-RXD0 | 以太网 RXD0, 未使用 |
| 34 | PC5 | PC5-RMII-RXD1 | 以太网 RXD1, 未使用 |
| 63 | PC6 | PC6-DCMI-D0 | USART6 TX, J3-9; 与摄像头 D0 复用 |
| 64 | PC7 | PC7-DCMI-D1 | USART6 RX, J3-10; 与摄像头 D1 复用 |
| 65 | PC8 | PC8-SDIO-D0 | SDIO D0, 未使用 |
| 66 | PC9 | PC9-SDIO-D1 | SDIO D1, 未使用 |
| 78 | PC10 | PC10-SDIO-D2 | SDIO D2, 未使用 |
| 79 | PC11 | PC11-SDIO-D3 | SDIO D3, 未使用 |
| 80 | PC12 | PC12-SDIO-CLK | SDIO CLK, 未使用 |
| 7 | PC13 | PC13 | J10-3, 未使用 |
| 8 | PC14 | PC14-OSC32_IN | RTC 晶振输入 |
| 9 | PC15 | PC15-OSC32_OUT | RTC 晶振输出 |
| 81 | PD0 | PD0-CAN1-RX | CAN1 接收, 未使用 |
| 82 | PD1 | PD1-CAN1-TX | CAN1 发送, 未使用 |
| 83 | PD2 | PD2-SDIO-CMD | SDIO CMD, 未使用 |
| 84 | PD3 | PD3-Card-CD | SD 卡检测, 未使用 |
| 85 | PD4 | PD4 | J10-7, 未使用 |
| 86 | PD5 | PD5-USART2-TX | RS485 TX, 未使用 |
| 87 | PD6 | PD6-USART2-RX | RS485 RX, 未使用 |
| 88 | PD7 | PD7-485-DE | RS485 方向控制, 未使用 |
| 55 | PD8 | PD8 | J3-19, 未使用 |
| 56 | PD9 | PD9 | J3-20, 未使用 |
| 57 | PD10 | PD10-DCMI-PWDN | 摄像头 PWDN, J3-17, 未使用 |
| 58 | PD11 | PD11-DCMI-RESET | 摄像头 RESET, J3-18, 未使用 |
| 59 | PD12 | PD12 | TIM4 CH1, J10-11 |
| 60 | PD13 | PD13 | TIM4 CH2, J10-10 |
| 61 | PD14 | PD14-DCMI-SCL | TIM4 CH3, J10-9; 与摄像头 SCCB SCL 复用 |
| 62 | PD15 | PD15-DCMI-SDA | TIM4 CH4, J10-8; 与摄像头 SCCB SDA 复用 |

### 3.3 端口 E

| 引脚 | 端口 | 原理图网络 | 本项目用途 |
| --- | --- | --- | --- |
| 97 | PE0 | PE0-DCMI-D2 | 摄像头 D2, J3-11, 未使用 |
| 98 | PE1 | PE1-DCMI-D3 | 摄像头 D3, J3-12, 未使用 |
| 1 | PE2 | PE2 | 未使用 |
| 2 | PE3 | PE3-FLASH-CS | W25Q128 片选, 未使用 |
| 3 | PE4 | PE4-DCMI-D4 | 摄像头 D4, J3-13, 未使用 |
| 4 | PE5 | PE5-DCMI-D5 | 摄像头 D5, J3-15, 未使用 |
| 5 | PE6 | PE6-DCMI-D6 | 摄像头 D6, J3-16, 未使用 |
| 38 | PE7 | PE7-NRF-CE | NRF24L01 CE, 未使用 |
| 39 | PE8 | PE8-NRF-CSN | NRF24L01 CSN, 未使用 |
| 40 | PE9 | PE9-NRF-IRQ | NRF24L01 IRQ, 未使用 |
| 41 | PE10 | PE10-SW1 | 按键 SW1, 低有效 |
| 42 | PE11 | PE11-SW2 | 按键 SW2, EXTI 下降沿, 低有效 |
| 43 | PE12 | PE12-SW3 | 按键 SW3, 低有效 |
| 44 | PE13 | PE13-LED1 | LED1, 低电平点亮 |
| 45 | PE14 | PE14-LED2 | LED2, 低电平点亮 |
| 46 | PE15 | PE15-LED3 | LED3, 低电平点亮 |

## 4. 接插件定义

### 4.1 J3: 2x10 扩展排针

| 引脚 | 网络 | 引脚 | 网络 |
| --- | --- | --- | --- |
| 1 | 5 V | 2 | GND |
| 3 | PB0 | 4 | PB1 |
| 5 | PB7 | 6 | PA4 |
| 7 | PA6 | 8 | PA5 |
| 9 | PC6 | 10 | PC7 |
| 11 | PE0 | 12 | PE1 |
| 13 | PE4 | 14 | PB6 |
| 15 | PE5 | 16 | PE6 |
| 17 | PD10 | 18 | PD11 |
| 19 | PD8 | 20 | PD9 |

J3-9 与 J3-10 为 USART6 TX/RX, 3.3 V TTL. J3-14 为 PB6, J3-5 为 PB7.

### 4.2 J10: 2x6 扩展排针

| 引脚 | 网络 | 引脚 | 网络 |
| --- | --- | --- | --- |
| 1 | 3.3 V | 2 | GND |
| 3 | PC13 | 4 | PC0 |
| 5 | PA3 | 6 | PA0 |
| 7 | PD4 | 8 | PD15 |
| 9 | PD14 | 10 | PD13 |
| 11 | PD12 | 12 | GND |

TIM4 四路 PWM 位于 J10-11 (PD12), J10-10 (PD13), J10-9 (PD14), J10-8 (PD15).

### 4.3 其他接插件

| 接口 | 引脚定义 | 用途 |
| --- | --- | --- |
| J1 | 20 针 JTAG, 含 PA13, PA14, PB3, PB4, PA15, NRST | 调试与烧录 |
| J4 | 1 VBUS, 2 D-, 3 D+, 4 ID, 5 GND | Mini-USB 设备, PA11/PA12 |
| J6 | DB9, 2 = USART1_TX, 3 = USART1_RX, 5 = GND | RS232 调试串口 |
| J7 | USB-A, 1 VBUS, 2 D-, 3 D+, 4 GND | USB 主机, PB14/PB15 |
| J5 | 1 3.3 V, 2 GND, 3 PE7, 4 PE8, 5 PB10, 6 PC3, 7 PC2, 8 PE9 | NRF24L01 座, SPI2 |
| J8 | 1 VDD, 2 DATA/PB1, 3 GND, 4 GND | DS18B20 座 |
| J9 | CAN1H, CAN1L, 120 Ω 终端 | CAN1 总线 |

### 4.4 J1 调试排针

J1 不是标准 20 针 JTAG 排列: 奇数脚为信号, 偶数脚为地, 1 脚为 3.3 V.

| J1 引脚 | 信号 |
| --- | --- |
| 1 | 3.3 V |
| 3 | PB4-JNTRST |
| 5 | PA15-JTDI |
| 7 | PA13-JTMS/SWDIO |
| 9 | PA14-JTCK/SWCLK |
| 11 | PB3-JTDO |
| 13 | NRST |
| 15, 17, 19 | 未连接 |
| 2, 4, 6, 8, 10, 12, 14, 16, 18, 20 | GND |

## 5. 板载外设占用

| 外设 | 引脚 | 与项目的冲突 |
| --- | --- | --- |
| W25Q128 SPI Flash | PE3 CS, PB10 SCK, PC2 MISO, PC3 MOSI | 与 NRF24L01 共用 SPI2, 本项目未使用 |
| 24C02 EEPROM | PB8 SCL, PB9 SDA, 4.7 kΩ 上拉 | 板载 I2C1 总线, 地址 0x50; 与 MPU6050 共用 |
| LAN8720 以太网 | PA1, PA2, PA7, PA8, PB11, PB12, PB13, PC1, PC4, PC5 | 本项目未使用 |
| SD 卡 | PC8-PC12, PD2, PD3 | 本项目未使用 |
| USB 设备 | PA11, PA12 | 本项目未使用 |
| USB 主机 | PB14, PB15 | 本项目未使用 |
| CAN1 | PD0, PD1 | 本项目未使用 |
| CAN2 | PB5, PB6 | PB6 与方案 B 的 I2C1 SCL 复用; 当前方案 A 不使用 PB6 |
| RS485 | PD5, PD6, PD7 | 本项目未使用 |
| NRF24L01 | PE7, PE8, PE9, SPI2 | 本项目未使用 |
| DS18B20 | PB1 | 本项目未使用 |
| DCMI 摄像头 | PA4, PA6, PB7, PC6, PC7, PD10, PD11, PD14, PD15, PE0, PE1, PE4, PE5, PE6 | 与 USART6, TIM4 部分复用, 本项目禁用摄像头 |
| 按键 | PE10, PE11, PE12 | 本项目使用 |
| LED | PE13, PE14, PE15 | 本项目使用 |

## 6. I2C1 接线方案

原理图板载 I2C1 为 PB8/PB9, 连接 24C02 EEPROM, 并有 4.7 kΩ 上拉. 工程已确认采用方案 A, `.ioc` 与生成的 I2C 初始化均已改为 PB8/PB9.

| 方案 | 引脚 | 物理连接 | 上拉 | 状态 |
| --- | --- | --- | --- | --- |
| A | PB8/PB9 | 24C02 EEPROM U2-6/U2-5 | 板载 4.7 kΩ | 已采用 |
| B | PB6/PB7 | J3-14 与 J3-5 | 依赖 MPU6050 模块自带上拉 | 备选, 当前不用 |

方案 A 的代价是 PB8/PB9 未引到排针, 需从 U2 的引脚 5 与 6 引出 SDA/SCL, 并共用 3.3 V 与 GND.

方案 B 仅在以下条件同时成立时可工作, 不得与方案 A 同时启用:

1. CAN2 不初始化, U8 不参与通信.
2. DCMI 不使用.
3. MPU6050 模块自带 SCL/SDA 上拉, 典型 4.7 kΩ.
4. 不要求与板载 24C02 共用总线.

采用方案 B 时, PB6 作为 I2C1 SCL 会驱动 U8 的 TXD, PB7 作为 I2C1 SDA 会占用 DCMI_VSYNC. 该接法只作为免焊接的临时替代.

## 7. MPU6050 接线

MPU6050 模块供电 3.3 V, 逻辑电平 3.3 V, 地址由 AD0 决定:

| AD0 | 7 位地址 |
| --- | --- |
| 0 | `0x68` |
| 1 | `0x69` |

方案 A 接线:

| MPU6050 | 开发板 |
| --- | --- |
| VCC | 3.3 V |
| GND | GND |
| SCL | PB8, U2-6 |
| SDA | PB9, U2-5 |
| AD0 | GND |

方案 B 接线:

| MPU6050 | 开发板 |
| --- | --- |
| VCC | 3.3 V |
| GND | GND |
| SCL | PB6, J3-14 |
| SDA | PB7, J3-5 |
| AD0 | GND |

方案 B 不得连接 5 V 供电. 若模块板载稳压器支持 5 V, 仍建议使用 3.3 V, 避免 J3-1 的 5 V 与逻辑电平不匹配.

## 8. 调试与串口接线

### 8.1 SWD

| 信号 | MCU 引脚 | J1 引脚 |
| --- | --- | --- |
| SWDIO | PA13 | 7 |
| SWCLK | PA14 | 9 |
| GND | GND | 与调试器共地 |
| 3.3 V | 3.3 V | 可选, 仅在目标未供电时使用 |

### 8.2 USART1 调试日志

USART1 经 SP3232 转换为 RS232 电平, 接口为 J6 DB9. 不能把 3.3 V TTL 串口直接接到 DB9 的 2/3 脚.

| DB9 引脚 | 信号 | 方向 |
| --- | --- | --- |
| 2 | USART1_TX | MCU 到上位机 |
| 3 | USART1_RX | 上位机到 MCU |
| 5 | GND | 共地 |

上位机使用 USB-RS232 转换器, 波特率 115200.

### 8.3 USART6 仿真链路

USART6 为 3.3 V TTL, 位于 J3-9 (PC6 TX) 与 J3-10 (PC7 RX), 波特率 921600. 使用 USB-TTL 转换器时, 转换器 TX 接 J3-10, RX 接 J3-9, GND 共地. 不得接入 RS232 电平.

PC6/PC7 同时是 DCMI D0/D1. 使用 USART6 时不得启用摄像头.

## 9. 上电前检查

1. 用万用表测 3.3 V 与 GND 之间电阻, 不应小于 100 Ω; 若接近 0, 停止上电.
2. 上电后测 3.3 V 在 3.2-3.4 V 之间.
3. 测 PB8/PB9 对 3.3 V 的电阻, 应约为 4.7 kΩ.
4. 测 PE13/PE14/PE15 对 3.3 V 的电阻, 应约为 1 kΩ.
5. 测 PE10/PE11/PE12 对 3.3 V 的电阻, 应约为 10 kΩ.
6. 按 SW1/SW2/SW3, 对应引脚应被拉到 0 V.
7. 用示波器确认 8 MHz 晶振起振, 32.768 kHz 晶振起振.
8. 用示波器确认 PD12-PD15 的 PWM 频率与脉宽.

## 10. 与固件配置的差异清单

| 项 | 原理图 | 当前 `.ioc` / 固件 | 处理 |
| --- | --- | --- | --- |
| I2C1 引脚 | PB8/PB9 (24C02) | PB8/PB9 | 一致, MPU6050 与 24C02 共用总线 |
| USART1 | PA9/PA10 + SP3232 RS232 | PA9/PA10, 115200 | 一致, 上位机需 RS232 转换器 |
| USART6 | PC6/PC7, J3-9/10 | PC6/PC7, 921600 | 一致 |
| TIM4 | PD12-PD15, J10 | PD12-PD15 | 一致 |
| 按键 | PE10-PE12, 外部 10 kΩ 上拉 | PE10-PE12, 内部上拉 | 一致, 内部上拉与外部上拉并联 |
| LED | PE13-PE15, 低电平点亮 | PE13-PE15, 初始高电平 | 一致, 初始为灭 |
| RTC | LSE 32.768 kHz, PC14/PC15 | LSE | 一致 |
| HSE | 8 MHz, PH0/PH1 | HSE 8 MHz | 一致 |
| 看门狗 | 内部 IWDG | IWDG | 一致 |
| MPU6050 | 无板载器件 | 外接 | 按第 7 节接线 |

## 11. 待确认事项

1. U8 (SIT1050) 是否实际焊接. 该器件仅在改用方案 B 时影响电气负载, 方案 A 不受影响.
2. 24C02 的地址是否为 `0x50` (A0/A1/A2 接地), 与外接 MPU6050 的 `0x68` 不冲突.
3. 板载 5 V 输入来源与最大电流, 是否足以驱动外接 MPU6050 模块.
