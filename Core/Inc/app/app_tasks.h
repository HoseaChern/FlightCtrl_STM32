/**
 * @file app_tasks.h
 * @brief 应用层任务入口声明.
 *
 * 分工:
 * 1. CubeMX 在 freertos.c 中生成 defaultTask 及其入口 StartDefaultTask; defaultTask 保持空转.
 * 2. 本文件只声明应用层函数, 不包含 CubeMX 生成代码.
 * 3. freertos.c 的 USER CODE 区调用 App_TasksInit() 创建四个应用任务.
 *
 * 这样安排的依据: CubeMX 重新生成代码时只保留 USER CODE 区, 应用层声明与实现
 * 放在独立文件中, 生成区不会被覆盖, 任务逻辑也不会与生成代码耦合.
 */

#ifndef APP_TASKS_H
#define APP_TASKS_H

#include "cmsis_os.h"

/**
 * @brief 创建 Task_Control, Task_Comm, Task_Status, Task_Log 四个任务.
 *
 * 语法说明: osThreadId 是 CMSIS-RTOS v1 的任务句柄类型, 在 FreeRTOS 后端
 * 等价于 TaskHandle_t. 该函数必须在调度器启动前调用, 与 CubeMX 生成
 * defaultTask 的时机一致. defaultTask 不作为应用任务使用, 保持空转.
 */
void App_TasksInit(void);

/** @brief Task_Control 入口: 5 ms 周期, 当前负责喂独立看门狗. */
void App_TaskControl(void const* argument);

/** @brief Task_Comm 入口: 1 ms 周期, 解析 USART6 帧并推进发送队列. */
void App_TaskComm(void const* argument);

/** @brief Task_Status 入口: 50 ms 周期, 按键扫描, LED 心跳与 100 ms 慢循环. */
void App_TaskStatus(void const* argument);

/** @brief Task_Log 入口: 1 s 周期, 输出启动横幅, 按键/状态事件与 5 s 汇总. */
void App_TaskLog(void const* argument);

#endif
