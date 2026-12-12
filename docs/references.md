# 参考来源

本文件按 [设计文档](design.md) 中首次出现的顺序编号. 定量结论优先采用官方数据手册, 参考手册与源码. 访问日期均为 2026-12-11.

1. Open Robotics. Gazebo Harmonic documentation. <https://gazebosim.org/docs/harmonic/>. 用于物理步进, 系统插件与传感器接口.
2. STMicroelectronics. RM0090 Reference manual: STM32F405/415, STM32F407/417, STM32F427/437, STM32F429/439. <https://www.st.com/resource/en/reference_manual/rm0090-stm32f405415-stm32f407417-stm32f427437-and-stm32f429439-advanced-armbased-32bit-mcus-stmicroelectronics.pdf>. 用于 DMA 请求映射, USART, I2C, TIM, IWDG, RTC 与 NVIC 寄存器定义.
3. Open Robotics. Gazebo Sim system plugin API, version 8. <https://gazebosim.org/api/sim/8/>. 用于仿真环境插件挂载点与链路力施加接口.
4. InvenSense. MPU-6000 and MPU-6050 Register Map and Descriptions. <https://invensense.tdk.com/wp-content/uploads/2015/02/MPU-6000-Register-Map1.pdf>. 用于寄存器地址, 量程编码与数据格式.
5. InvenSense. MPU-6000 and MPU-6050 Product Specification. <https://invensense.tdk.com/wp-content/uploads/2015/02/MPU-6000-Datasheet1.pdf>. 用于量程, 灵敏度, 噪声与供电参数.
6. FreeRTOS. Customization: `configKERNEL_INTERRUPT_PRIORITY`, `configMAX_SYSCALL_INTERRUPT_PRIORITY` and `configMAX_API_CALL_INTERRUPT_PRIORITY`. <https://www.freertos.org/Documentation/02-Kernel/03-Supported-devices/02-Customization>. 用于中断优先级边界与 `FromISR` API 约束.
7. FreeRTOS. The FreeRTOS Kernel Book, chapter 7: Interrupt Management. <https://github.com/FreeRTOS/FreeRTOS-Kernel-Book/blob/main/ch07.md>. 用于 Cortex-M 中断嵌套与临界区说明.
8. FreeRTOS. heap_4 memory manager source. <https://github.com/FreeRTOS/FreeRTOS-Kernel/blob/main/portable/MemMang/heap_4.c>. 用于堆分配与合并策略.
9. STMicroelectronics. STM32F407VE datasheet. <https://www.st.com/resource/en/datasheet/stm32f407ve.pdf>. 用于内核频率, Flash/RAM 容量, 外设数量与电气参数.
10. PlatformIO. ST STM32 platform documentation. <https://docs.platformio.org/en/latest/platforms/ststm32.html>. 用于 `framework = stm32cube`, `src_dir`, `build_src_filter` 与 `extra_scripts` 语义.
11. STMicroelectronics. STM32CubeF4 firmware package, version 1.28.3. <https://github.com/STMicroelectronics/STM32CubeF4>. 用于 HAL 驱动行为与版本核对.
12. David Anson. markdownlint rules. <https://github.com/DavidAnson/markdownlint/blob/main/doc/Rules.md>. 用于文档检查判据.
13. 浩普电子. STM32F407VET6 开发板原理图, 图页 `407VET6-8720.Sch`, 2022-05-07. 随板附带 PDF, SHA-256 `fb7ed0fd455fd1049b963153702bc6dc516475c9668d7a33051568124bf5099f`. 用于电源, 引脚, 接插件与板载外设定义.

14. PX4. Controller Diagrams. <https://docs.px4.io/main/en/flight_stack/controller_diagrams.html>. 用于位置, 速度, 姿态与角速度级联结构.
15. T. Lee, M. Leok, N. H. McClamroch. Geometric tracking control of a quadrotor UAV on SE(3). IEEE CDC, 2010. <https://doi.org/10.1109/CDC.2010.5717652>. 用于姿态误差与力矩的几何描述.
16. PX4. Multicopter PID Tuning Guide (Manual/Basic). <https://docs.px4.io/main/en/config_mc/pid_tuning_guide_multicopter_basic>. 用于级联 PID 的调参与带宽约束.

## 访问校验说明

1. 对 ST 官方站点与 TDK 站点的脚本请求返回 567 或 503, 链接为官方地址, 未能用自动请求校验内容可用性. 使用前在浏览器中确认文件版本.
2. Gazebo, FreeRTOS, PlatformIO, GitHub 链接已用 `curl` 返回 200.
3. Gazebo Harmonic 与 Ubuntu 24.04 的具体包版本未在本仓库锁定. 仿真环境实现时需记录 `gz sim --versions`.
4. MPU6050 模块的板载上拉阻值与稳压芯片型号依赖具体模块, 未核实. 台架测试前需测量.
5. 电机与桨叶的推力系数 $k_T$ 与反扭矩系数 $c$ 为理论建议值, 尚未台架标定.
