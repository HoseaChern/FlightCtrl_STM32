/**
 * @file app_tasks.c
 * @brief M0 阶段的 FreeRTOS 任务实现.
 *
 * 分层约束:
 * 1. CubeMX 生成区不手工修改, 任务创建与入口挂接全部放在 USER CODE 区.
 * 2. 本文件只依赖 CMSIS-RTOS 与 HAL 接口, 不直接操作寄存器.
 * 3. 任务周期由 FreeRTOS tick 给出, configTICK_RATE_HZ = 1000, 即 1 tick = 1 ms.
 *
 * 任务与优先级:
 * Task_Control  6  5 ms   喂狗, 后续承载姿态控制
 * Task_Comm     5  1 ms   后续承载协议解析
 * Task_Status   3  100 ms LED 心跳
 * Task_Log      2  1 s    栈高水位日志
 * defaultTask   3  -       CubeMX 生成的空转任务, 不承载业务
 */

#include "app/app_tasks.h"

#include "app/control/attitude.h"
#include "app/drivers/mpu6050.h"
#include "app/protocol/uart_protocol.h"
#include "i2c.h"

#include <stdio.h>
#include <string.h>

#include "FreeRTOS.h"
#include "iwdg.h"
#include "main.h"
#include "task.h"
#include "usart.h"

/* 周期常量. 单位 ms, pdMS_TO_TICKS 在编译期换算为 tick 数. */
#define APP_TASK_CONTROL_PERIOD_MS 5U
#define APP_TASK_COMM_PERIOD_MS 1U
#define APP_TASK_STATUS_PERIOD_MS 100U
#define APP_TASK_STATUS_HALF_TICKS 5U
#define APP_TASK_LOG_PERIOD_MS 1000U

/* 任务栈深度, 单位为 StackType_t 字 (Cortex-M4 上 1 字 = 4 字节).
 * 数值与 docs/architecture.md 的内存预算表对应. */
#define APP_STACK_CONTROL_WORDS 512U
#define APP_STACK_COMM_WORDS 192U
#define APP_STACK_STATUS_WORDS 128U
#define APP_STACK_LOG_WORDS 256U

/* 任务句柄只在创建后被日志任务读取, 因此使用文件内静态变量, 不暴露到其他模块.
 * 语法: osThreadId 是 CMSIS-RTOS v1 的句柄类型, 可传给 FreeRTOS 的 TaskHandle_t
 * 接口, 但需要显式转换. */
static osThreadId status_handle;
static osThreadId control_handle;
static osThreadId comm_handle;
static osThreadId log_handle;
static Mpu6050Data imu_data;
static AttitudeEuler attitude;
static uint32_t imu_read_us;
static HAL_StatusTypeDef imu_status;

/* osThreadDef 是 CMSIS-RTOS v1 的宏, 在文件作用域展开为一个静态任务定义:
 * 参数依次为 任务名, 入口函数, 优先级, 实例数, 栈深度(字).
 * 该宏必须放在文件作用域, 因为展开结果包含静态对象定义.
 * 优先级使用 osPriority 枚举: Realtime=6, High=5, Normal=3, BelowNormal=2. */
osThreadDef(Task_Control, App_TaskControl, osPriorityRealtime, 0, APP_STACK_CONTROL_WORDS);
osThreadDef(Task_Comm, App_TaskComm, osPriorityHigh, 0, APP_STACK_COMM_WORDS);
osThreadDef(Task_Status, App_TaskStatus, osPriorityNormal, 0, APP_STACK_STATUS_WORDS);
osThreadDef(Task_Log, App_TaskLog, osPriorityBelowNormal, 0, APP_STACK_LOG_WORDS);

/**
 * @brief 读取指定任务的剩余栈, 单位为字.
 * @param handle 任务句柄.
 *
 * 语法说明: uxTaskGetStackHighWaterMark 返回任务运行以来的最小剩余栈.
 * 数值越接近 0 表示栈越紧张; 该接口需要 INCLUDE_uxTaskGetStackHighWaterMark=1,
 * 已在 FreeRTOSConfig.h 的 USER CODE Defines 区启用.
 */
static unsigned int stack_words(osThreadId handle) {
    return (unsigned int)uxTaskGetStackHighWaterMark((TaskHandle_t)handle);
}

/**
 * @brief 创建四个应用任务.
 *
 * 调用时机: MX_FREERTOS_Init() 内, 调度器启动之前. 此时创建的任务处于就绪态,
 * 但尚未运行, 与 CubeMX 创建 defaultTask 的语义一致.
 *
 * configASSERT 在 FreeRTOSConfig.h 中定义为死循环, 用于在堆不足或创建失败时
 * 立即停在现场, 便于调试器定位, 而不是继续运行空句柄.
 */
void App_TasksInit(void) {
    UartProtocol_Init();
    Attitude_Init();
    imu_status = MPU6050_Init(&hi2c1);
    static char boot_msg[64];
    int boot_len = snprintf(
        boot_msg,
        sizeof(boot_msg),
        "[M2] init bz=%.1f\r\n",
        (double)MPU6050_GetGyroBiasZ()
    );
    HAL_UART_Transmit(&huart1, (uint8_t*)boot_msg, (uint16_t)boot_len, 100U);
    static char imu_msg[40];
    int imu_len = snprintf(
        imu_msg,
        sizeof(imu_msg),
        "[M2] imu=%d who=0x%02X\r\n",
        (int)imu_status,
        MPU6050_GetWhoAmI()
    );
    if (imu_len > 0) {
        HAL_UART_Transmit(&huart1, (uint8_t*)imu_msg, (uint16_t)imu_len, 100U);
    }

    /* osThreadCreate 的第二个参数是任务参数; M0 不使用, 传 NULL. */
    control_handle = osThreadCreate(osThread(Task_Control), NULL);
    comm_handle = osThreadCreate(osThread(Task_Comm), NULL);
    status_handle = osThreadCreate(osThread(Task_Status), NULL);
    log_handle = osThreadCreate(osThread(Task_Log), NULL);

    configASSERT(control_handle != NULL);
    configASSERT(comm_handle != NULL);
    configASSERT(status_handle != NULL);
    configASSERT(log_handle != NULL);
}

/**
 * @brief Task_Control: 5 ms 周期任务.
 *
 * M0 阶段只做两件事:
 * 1. 刷新 IWDG. MX_IWDG_Init() 在调度器启动前已启动看门狗, 超时 1 s;
 *    若无人刷新, 系统会每 1 s 复位一次.
 * 2. 用 vTaskDelay 让出 CPU. vTaskDelay 的参数是 tick 数, 当前 5 tick = 5 ms.
 *
 * 限制: vTaskDelay 是相对延时, 任务执行时间会累加到周期上. M0 只验证调度,
 * 进入控制环前改为 vTaskDelayUntil, 并在 CubeMX 中启用 INCLUDE_vTaskDelayUntil.
 */
void App_TaskControl(void const* argument) {
    (void)argument;

    for (;;) {
        HAL_IWDG_Refresh(&hiwdg);
        if (MPU6050_Read(&hi2c1, &imu_data) == HAL_OK) {
            const float accel[3] = {imu_data.ax, imu_data.ay, imu_data.az};
            const float gyro[3] = {imu_data.gx, imu_data.gy, imu_data.gz};
            Attitude_Update(accel, gyro, (float)APP_TASK_CONTROL_PERIOD_MS / 1000.0f);
            attitude = Attitude_GetEuler();
            imu_read_us = imu_data.read_us;
        }
        UartProtocol_SendTelemetry();
        vTaskDelay(pdMS_TO_TICKS(APP_TASK_CONTROL_PERIOD_MS));
    }
}

/**
 * @brief Task_Comm: 1 ms 周期任务.
 *
 * M0 阶段为空转, 用于验证 1 ms 任务能与 5 ms/100 ms/1 s 任务共存.
 * M1 将在这里排空 USART6 DMA 环形缓冲并运行协议状态机.
 */
void App_TaskComm(void const* argument) {
    (void)argument;

    for (;;) {
        UartProtocol_Process();
        vTaskDelay(pdMS_TO_TICKS(APP_TASK_COMM_PERIOD_MS));
    }
}

/**
 * @brief Task_Status: 100 ms 周期任务.
 *
 * LED1 接 PE13, 低电平点亮. 每 5 个 100 ms 周期翻转一次, 即半周期 500 ms,
 * 对应 1 Hz 方波. 计数初值为 0, 第一次翻转发生在第 5 次循环.
 */
void App_TaskStatus(void const* argument) {
    (void)argument;
    uint32_t half_ticks = 0U;

    for (;;) {
        if (++half_ticks >= APP_TASK_STATUS_HALF_TICKS) {
            half_ticks = 0U;
            HAL_GPIO_TogglePin(LED1_GPIO_Port, LED1_Pin);
        }
        vTaskDelay(pdMS_TO_TICKS(APP_TASK_STATUS_PERIOD_MS));
    }
}

/**
 * @brief Task_Log: 1 s 周期任务, 输出各任务剩余栈.
 *
 * 格式说明:
 * - %lu 对应 unsigned long, 这里用于秒计数.
 * - %u 对应 unsigned int, 这里用于栈字数和分配值.
 * - \r\n 兼容串口终端与 PlatformIO monitor.
 *
 * 缓冲区使用 static, 避免在任务栈上再分配 128 字节; snprintf 的返回值是
 * 理论写入长度, 若大于缓冲区则实际发生截断, 发送长度必须钳位到 sizeof(line)-1.
 *
 * HAL_UART_Transmit 是阻塞发送, 115200 bps 下 80 字节约 7 ms. 该任务优先级最低,
 * 阻塞只影响自身, 不影响 Control/Comm/Status.
 */
void App_TaskLog(void const* argument) {
    (void)argument;
    static char line[128];

    for (;;) {
        int length = snprintf(
            line,
            sizeof(line),
            "[M2] t=%lus imu=%d who=0x%02X r=%ld p=%ld y=%ld us=%lu\r\n",
            (unsigned long)(xTaskGetTickCount() / configTICK_RATE_HZ),
            (int)imu_status,
            MPU6050_GetWhoAmI(),
            (long)(attitude.roll * 57295.7795f),
            (long)(attitude.pitch * 57295.7795f),
            (long)(attitude.yaw * 57295.7795f),
            (unsigned long)imu_read_us
        );
        if (length > 0) {
            if (length >= (int)sizeof(line)) {
                length = (int)sizeof(line) - 1;
            }
            HAL_UART_Transmit(&huart1, (uint8_t*)line, (uint16_t)length, 100U);
        }
        vTaskDelay(pdMS_TO_TICKS(APP_TASK_LOG_PERIOD_MS));
    }
}

/**
 * @brief FreeRTOS 栈溢出钩子.
 * @param task 发生溢出的任务句柄.
 * @param task_name 任务名.
 *
 * configCHECK_FOR_STACK_OVERFLOW=2 时, 内核在任务切换时检查栈填充标记.
 * 该钩子运行在调度器上下文, 不能调用会阻塞的 FreeRTOS API, 因此只使用
 * HAL 阻塞串口发送, 然后关闭中断并停在死循环. IWDG 会在 1 s 后复位系统,
 * 复位现场由调试器或重启计数保留.
 */
void vApplicationStackOverflowHook(TaskHandle_t task, char* task_name) {
    (void)task;
    static const char prefix[] = "\r\n[FATAL] stack overflow: ";
    static const char suffix[] = "\r\n";

    HAL_UART_Transmit(&huart1, (uint8_t*)prefix, sizeof(prefix) - 1U, 100U);
    HAL_UART_Transmit(&huart1, (uint8_t*)task_name, (uint16_t)strlen(task_name), 100U);
    HAL_UART_Transmit(&huart1, (uint8_t*)suffix, sizeof(suffix) - 1U, 100U);

    taskDISABLE_INTERRUPTS();
    for (;;) {
    }
}
