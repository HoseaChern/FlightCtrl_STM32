/**
 * @file app_tasks.h
 * @brief 应用层任务入口声明.
 *
 * 分工:
 * 1. CubeMX 在 freertos.c 中生成 defaultTask 及其入口 StartDefaultTask.
 * 2. 本文件只声明应用层函数, 不包含 CubeMX 生成代码.
 * 3. freertos.c 的 USER CODE 区调用 App_TasksInit() 与 App_TaskStatus().
 *
 * 这样安排的依据: CubeMX 重新生成代码时只保留 USER CODE 区, 应用层声明与实现
 * 放在独立文件中, 生成区不会被覆盖, 任务逻辑也不会与生成代码耦合.
 */

#ifndef APP_TASKS_H
#define APP_TASKS_H

#include "cmsis_os.h"

/**
 * @brief 创建 Task_Control, Task_Comm, Task_Log 三个任务.
 * @param status_handle CubeMX 生成的 defaultTask 句柄, 复用为 Task_Status.
 *
 * 语法说明: osThreadId 是 CMSIS-RTOS v1 的任务句柄类型, 在 FreeRTOS 后端
 * 等价于 TaskHandle_t. 该函数必须在调度器启动前调用, 与 CubeMX 生成
 * defaultTask 的时机一致.
 */
void App_TasksInit(osThreadId status_handle);

/** @brief Task_Control 入口: 5 ms 周期, 当前负责喂独立看门狗. */
void App_TaskControl(void const* argument);

/** @brief Task_Comm 入口: 1 ms 周期, M0 阶段为空转, M1 接入协议解析. */
void App_TaskComm(void const* argument);

/** @brief Task_Status 入口: 100 ms 周期, 翻转 LED1, 复用 defaultTask. */
void App_TaskStatus(void const* argument);

/** @brief Task_Log 入口: 1 s 周期, 通过 USART1 输出任务栈高水位. */
void App_TaskLog(void const* argument);

#endif
