/**
 * @file app_tasks.c
 * @brief 应用任务, 控制循环与基础运行功能.
 *
 * 分层约束:
 * 1. CubeMX 生成区不手工修改, 任务创建与入口挂接全部放在 USER CODE 区.
 * 2. 周期任务使用 vTaskDelayUntil, 周期不累加执行时间.
 * 3. 控制周期默认 5 ms, 可在 app_config.h 中改为 10 ms.
 * 4. 任务只调用纯控制模块, 不直接操作 CubeMX 生成的外设初始化代码.
 */

#include "app/app_tasks.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "FreeRTOS.h"
#include "app/app_config.h"
#include "app/app_counters.h"
#include "app/control/attitude.h"
#include "app/control/flight_fsm.h"
#include "app/control/mixer.h"
#include "app/control/pid.h"
#include "app/drivers/motor.h"
#include "app/drivers/mpu6050.h"
#include "app/protocol/uart_protocol.h"
#include "i2c.h"
#include "iwdg.h"
#include "main.h"
#include "rtc.h"
#include "task.h"
#include "tim.h"
#include "usart.h"

/* 任务栈与队列尺寸: 控制任务最大, 日志任务只做串口格式化. */
#define APP_STACK_CONTROL_WORDS 512U
#define APP_STACK_COMM_WORDS 192U
#define APP_STACK_STATUS_WORDS 128U
#define APP_STACK_LOG_WORDS 256U

#define APP_KEY_COUNT 3U
#define APP_KEY_DEBOUNCE_SAMPLES 2U
#define APP_EVENT_QUEUE_SIZE 8U
#define APP_LOG_LINE 320U
#define APP_STATE_QUEUE_SIZE 8U
#define APP_TIME_MAGIC 0x5A5AU
#define APP_BIAS_MAGIC 0xB1A5U
#define APP_IMU_FAIL_TIMEOUT_MS 20U
#define APP_SETPOINT_TIMEOUT_MS 100U
#define APP_SIM_TIMEOUT_MS 100U

/* 按键事件记录按下/抬起与 RTC 时间戳, 由日志任务异步输出. */
typedef struct {
    uint8_t key;
    uint8_t pressed;
    uint8_t valid;
    uint8_t hour;
    uint8_t minute;
    uint8_t second;
    uint8_t year;
    uint8_t month;
    uint8_t date;
    uint16_t ms;
} AppKeyEvent;

/* LED 翻转事件由状态任务记录, 日志任务异步输出 [LED] 行. */
typedef struct {
    uint32_t tick_ms;
    uint16_t period_ms;
    uint8_t level;
} AppLedEvent;

/* 四个应用任务句柄, 由 App_TasksInit 创建. */
static osThreadId status_handle;
static osThreadId control_handle;
static osThreadId comm_handle;
static osThreadId log_handle;

/* 控制任务共享状态: 传感器, 姿态, FSM, PID 与外环积分. */
static Mpu6050Data imu_data;
static AttitudeEuler attitude;
static uint32_t imu_read_us;
static HAL_StatusTypeDef imu_status;
static FlightFsm flight;
static Pid pid_roll;
static float altitude_ref_m;
static float vertical_integral;
static float velocity_integral_n;
static float velocity_integral_e;
static float landing_still_s;
static Pid pid_pitch;
static Pid pid_yaw;
static MixerOutput mixer_output;
static uint16_t pwm_us[4] = {1000U, 1000U, 1000U, 1000U};
static uint8_t control_mode;
static uint8_t sensor_timeout;
static uint8_t setpoint_timeout;
static uint8_t i2c_failed;
static uint8_t sim_active;
static uint32_t imu_fail_ms;
static uint16_t control_time_100us;
static uint32_t reboot_count;
static uint8_t selftest_clock;
static uint8_t selftest_rtc;
static uint8_t selftest_iwdg;
static volatile uint32_t comm_heartbeat_tick;
static volatile uint32_t status_heartbeat_tick;
static volatile uint32_t comm_error_until;
static uint8_t task_fault;
static uint8_t control_fault;
static uint8_t comm_fault;
static uint8_t fault_latched;
static volatile uint8_t wdg_pause;
static uint32_t control_overrun_count;

/* 基础运行状态: 按键消抖, 自检, 故障标志与计数器. */
static volatile uint8_t led_anomaly;
static uint8_t key_stable[APP_KEY_COUNT];
static uint8_t key_count[APP_KEY_COUNT];
static uint8_t calibration_valid;
static uint8_t pwm_ok;
static const char* reset_cause = "OTHER";
static uint32_t imu_error_count;

/* 按键事件与状态迁移日志使用单生产者/单消费者环形队列. */
static AppKeyEvent event_queue[APP_EVENT_QUEUE_SIZE];
static volatile uint8_t event_head;
static volatile uint8_t event_tail;

#define APP_LED_QUEUE_SIZE 16U
static AppLedEvent led_queue[APP_LED_QUEUE_SIZE];
static volatile uint8_t led_head;
static volatile uint8_t led_tail;

static FlightState state_queue[APP_STATE_QUEUE_SIZE];
static volatile uint8_t state_head;
static volatile uint8_t state_tail;

osThreadDef(Task_Control, App_TaskControl, osPriorityRealtime, 0, APP_STACK_CONTROL_WORDS);
osThreadDef(Task_Comm, App_TaskComm, osPriorityHigh, 0, APP_STACK_COMM_WORDS);
osThreadDef(Task_Status, App_TaskStatus, osPriorityNormal, 0, APP_STACK_STATUS_WORDS);
osThreadDef(Task_Log, App_TaskLog, osPriorityBelowNormal, 0, APP_STACK_LOG_WORDS);

static const uint16_t key_pins[APP_KEY_COUNT] = {SW1_Pin, SW2_Pin, SW3_Pin};
static GPIO_TypeDef* const key_ports[APP_KEY_COUNT] = {SW1_GPIO_Port, SW2_GPIO_Port, SW3_GPIO_Port};
static const char* const key_names[APP_KEY_COUNT] = {"SW1", "SW2", "SW3"};

/** @brief 读取按键电平, 低电平表示按下. */
static uint8_t key_pressed(uint32_t index) {
    return (uint8_t)(HAL_GPIO_ReadPin(key_ports[index], key_pins[index]) == GPIO_PIN_RESET);
}

/** @brief 读取 RTC 时间与日期写入按键事件, 失败时置 valid=0. */
static void event_stamp(AppKeyEvent* event) {
    RTC_TimeTypeDef time = {0};
    RTC_DateTypeDef date = {0};
    event->valid = 0U;
    if (HAL_RTC_GetTime(&hrtc, &time, RTC_FORMAT_BCD) != HAL_OK ||
        HAL_RTC_GetDate(&hrtc, &date, RTC_FORMAT_BCD) != HAL_OK) {
        return;
    }
    uint16_t ms = (uint16_t)(((255U - time.SubSeconds) * 1000U) / 256U);
    event->ms = (ms >= 1000U) ? 999U : ms;
    event->hour = time.Hours;
    event->minute = time.Minutes;
    event->second = time.Seconds;
    event->year = date.Year;
    event->month = date.Month;
    event->date = date.Date;
    event->valid = 1U;
}

/** @brief 把按键事件压入队列; 队列满时丢弃并保留旧事件. */
static void event_push(uint8_t key, uint8_t pressed) {
    uint8_t next = (uint8_t)((event_head + 1U) % APP_EVENT_QUEUE_SIZE);
    if (next == event_tail) {
        return;
    }
    event_queue[event_head].key = key;
    event_queue[event_head].pressed = pressed;
    event_stamp(&event_queue[event_head]);
    event_head = next;
}

/** @brief 从按键队列取出一条事件, 空队列返回 0. */
static uint8_t event_pop(AppKeyEvent* event) {
    if (event_head == event_tail) {
        return 0U;
    }
    *event = event_queue[event_tail];
    event_tail = (uint8_t)((event_tail + 1U) % APP_EVENT_QUEUE_SIZE);
    return 1U;
}

/** @brief 记录一次状态变化, 供日志任务输出 [FSM] 行. */
static void state_log_push(FlightState state) {
    uint8_t next = (uint8_t)((state_head + 1U) % APP_STATE_QUEUE_SIZE);
    if (next == state_tail) {
        return;
    }
    state_queue[state_head] = state;
    state_head = next;
}

/** @brief 取出一个待打印的状态迁移, 空队列返回 0. */
static uint8_t state_log_pop(FlightState* state) {
    if (state_head == state_tail) {
        return 0U;
    }
    *state = state_queue[state_tail];
    state_tail = (uint8_t)((state_tail + 1U) % APP_STATE_QUEUE_SIZE);
    return 1U;
}

/** @brief 记录一次 LED1 翻转事件, 供日志任务输出 [LED] 行. */
static void led_log_push(uint8_t level, uint16_t period_ms) {
    uint8_t next = (uint8_t)((led_head + 1U) % APP_LED_QUEUE_SIZE);
    if (next == led_tail) {
        return;
    }
    led_queue[led_head].tick_ms = (uint32_t)xTaskGetTickCount() * portTICK_PERIOD_MS;
    led_queue[led_head].period_ms = period_ms;
    led_queue[led_head].level = level;
    led_head = next;
}

/** @brief 从 LED 事件队列取出一条事件. */
static uint8_t led_log_pop(AppLedEvent* event) {
    if (led_head == led_tail) {
        return 0U;
    }
    *event = led_queue[led_tail];
    led_tail = (uint8_t)((led_tail + 1U) % APP_LED_QUEUE_SIZE);
    return 1U;
}

/** @brief 记录三路按键初始电平并清空消抖计数. */
static void keys_init(void) {
    event_head = 0U;
    event_tail = 0U;
    for (uint32_t i = 0U; i < APP_KEY_COUNT; i++) {
        key_stable[i] = key_pressed(i);
        key_count[i] = 0U;
    }
}

/** @brief 50 ms 扫描三路按键, 连续两次一致才确认并产生事件. */
static void keys_scan(void) {
    for (uint32_t i = 0U; i < APP_KEY_COUNT; i++) {
        uint8_t raw = key_pressed(i);
        if (raw == key_stable[i]) {
            key_count[i] = 0U;
            continue;
        }
        key_count[i]++;
        if (key_count[i] < APP_KEY_DEBOUNCE_SAMPLES) {
            continue;
        }
        key_count[i] = 0U;
        key_stable[i] = raw;
        event_push((uint8_t)i, raw);
        if (i == 0U && raw != 0U) {
            led_anomaly ^= 1U;
        }
    }
}

/** @brief LED1 心跳: 正常 1 s 周期, 异常 0.5 s 周期. */
static void led_update(uint32_t status_ticks) {
    static uint32_t led_ticks;
    static uint8_t led_level;
    uint8_t fault = (led_anomaly != 0U) || (sensor_timeout != 0U) || (setpoint_timeout != 0U) ||
                    (i2c_failed != 0U);
    uint32_t half = (fault != 0U) ? 5U : 10U;
    led_ticks += status_ticks;
    if (led_ticks >= half) {
        led_ticks = 0U;
        led_level ^= 1U;
        HAL_GPIO_TogglePin(LED1_GPIO_Port, LED1_Pin);
        led_log_push(led_level, (uint16_t)(half * 100U));
    }
}

/** @brief 汇总 0x04 状态帧的 flags 位. */
static uint8_t status_flags(void) {
    uint8_t flags = 0U;
    if (sensor_timeout != 0U) {
        flags |= 0x01U;
    }
    if (setpoint_timeout != 0U) {
        flags |= 0x02U;
    }
    if (mixer_output.saturated != 0U) {
        flags |= 0x04U;
    }
    if (i2c_failed != 0U || (fault_latched & 0x08U) != 0U) {
        flags |= 0x08U;
    }
    if (led_anomaly != 0U) {
        flags |= 0x10U;
    }
    if (calibration_valid == 0U) {
        flags |= 0x40U;
    }
    if (task_fault != 0U || control_fault != 0U || (fault_latched & 0x20U) != 0U) {
        flags |= 0x20U;
    }
    if (comm_fault != 0U) {
        flags |= 0x80U;
    }
    return flags;
}

/** @brief BCD 字节转二进制, 用于 RTC 时间格式化. */
static uint8_t bcd_to_u8(uint8_t value) {
    return (uint8_t)(((value >> 4U) * 10U) + (value & 0x0FU));
}

/** @brief 使能 PWR 备份域访问, 供 RTC 备份寄存器读写. */
static void backup_init(void) {
    __HAL_RCC_PWR_CLK_ENABLE();
    HAL_PWR_EnableBkUpAccess();
}

/** @brief 从 BKP0R 读取并递增重启计数, 首次上电从 0 开始. */
static void reboot_count_init(void) {
    uint32_t count = RTC->BKP0R;
    if (count == 0xFFFFFFFFU) {
        count = 0U;
    }
    count++;
    RTC->BKP0R = count;
    reboot_count = count;
}

/** @brief 读取并清除复位标志, 返回复位原因字符串. */
static const char* reset_cause_text(void) {
    const char* text = "OTHER";
    if (__HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST)) {
        text = "IWDG";
    } else if (__HAL_RCC_GET_FLAG(RCC_FLAG_SFTRST)) {
        text = "SW";
    } else if (__HAL_RCC_GET_FLAG(RCC_FLAG_PORRST)) {
        text = "POR";
    } else if (__HAL_RCC_GET_FLAG(RCC_FLAG_PINRST)) {
        text = "PIN";
    } else if (__HAL_RCC_GET_FLAG(RCC_FLAG_BORRST)) {
        text = "BOR";
    }
    __HAL_RCC_CLEAR_RESET_FLAGS();
    return text;
}

/** @brief 把当前 RTC 时间与日期保存到备份寄存器. */
static void time_save(void) {
    RTC_TimeTypeDef time;
    RTC_DateTypeDef date;
    if (HAL_RTC_GetTime(&hrtc, &time, RTC_FORMAT_BCD) != HAL_OK ||
        HAL_RTC_GetDate(&hrtc, &date, RTC_FORMAT_BCD) != HAL_OK) {
        return;
    }
    RTC->BKP2R = ((uint32_t)time.Hours << 16U) | ((uint32_t)time.Minutes << 8U) | time.Seconds;
    RTC->BKP3R = ((uint32_t)date.Year << 16U) | ((uint32_t)date.Month << 8U) | date.Date;
}

/** @brief 首次上电记录时间, 后续上电恢复时间, 保证日志时间连续. */
static void time_init(void) {
    if (RTC->BKP1R == APP_TIME_MAGIC) {
        RTC_TimeTypeDef time = {0};
        RTC_DateTypeDef date = {0};
        time.Hours = (uint8_t)(RTC->BKP2R >> 16U);
        time.Minutes = (uint8_t)(RTC->BKP2R >> 8U);
        time.Seconds = (uint8_t)(RTC->BKP2R & 0xFFU);
        time.DayLightSaving = RTC_DAYLIGHTSAVING_NONE;
        time.StoreOperation = RTC_STOREOPERATION_RESET;
        date.Year = (uint8_t)(RTC->BKP3R >> 16U);
        date.Month = (uint8_t)(RTC->BKP3R >> 8U);
        date.Date = (uint8_t)(RTC->BKP3R & 0xFFU);
        date.WeekDay = RTC_WEEKDAY_MONDAY;
        (void)HAL_RTC_SetTime(&hrtc, &time, RTC_FORMAT_BCD);
        (void)HAL_RTC_SetDate(&hrtc, &date, RTC_FORMAT_BCD);
    } else {
        RTC->BKP1R = APP_TIME_MAGIC;
    }
    time_save();
}

/** @brief 从备份寄存器恢复陀螺零偏, 没有记录时保存当前标定值. */
static void bias_init(void) {
    if (imu_status != HAL_OK) {
        calibration_valid = 0U;
        return;
    }
    int16_t raw[3];
    if (RTC->BKP6R == APP_BIAS_MAGIC) {
        raw[0] = (int16_t)(RTC->BKP4R & 0xFFFFU);
        raw[1] = (int16_t)(RTC->BKP4R >> 16U);
        raw[2] = (int16_t)(RTC->BKP5R & 0xFFFFU);
        MPU6050_SetGyroBiasRaw(raw);
    } else {
        MPU6050_GetGyroBiasRaw(raw);
        RTC->BKP4R = (uint32_t)(uint16_t)raw[0] | ((uint32_t)(uint16_t)raw[1] << 16U);
        RTC->BKP5R = (uint32_t)(uint16_t)raw[2];
        RTC->BKP6R = APP_BIAS_MAGIC;
    }
    calibration_valid = 1U;
}

/** @brief 生成 USART1 日志时间戳; RTC 不可用时退回系统 tick. */
static void timestamp(char* out, size_t length) {
    RTC_TimeTypeDef time;
    RTC_DateTypeDef date;
    if (HAL_RTC_GetTime(&hrtc, &time, RTC_FORMAT_BCD) != HAL_OK ||
        HAL_RTC_GetDate(&hrtc, &date, RTC_FORMAT_BCD) != HAL_OK) {
        (
            void
        )snprintf(out, length, "t=%lus", (unsigned long)(xTaskGetTickCount() / configTICK_RATE_HZ));
        return;
    }
    uint16_t ms = (uint16_t)(((255U - time.SubSeconds) * 1000U) / 256U);
    if (ms >= 1000U) {
        ms = 999U;
    }
    (void)snprintf(
        out,
        length,
        "20%02u-%02u-%02u %02u:%02u:%02u.%03u",
        bcd_to_u8(date.Year),
        bcd_to_u8(date.Month),
        bcd_to_u8(date.Date),
        bcd_to_u8(time.Hours),
        bcd_to_u8(time.Minutes),
        bcd_to_u8(time.Seconds),
        (unsigned)ms
    );
}

/** @brief 阻塞发送一行 ASCII 日志, 超长截断到 APP_LOG_LINE. */
static void log_line(const char* line, int length) {
    if (length <= 0) {
        return;
    }
    if (length >= (int)APP_LOG_LINE) {
        length = (int)APP_LOG_LINE - 1;
    }
    (void)HAL_UART_Transmit(&huart1, (uint8_t*)line, (uint16_t)length, 100U);
}

/** @brief 重新配置 I2C1 引脚为上拉开漏, 防止总线悬空. */
static void i2c_bus_pullup(void) {
    GPIO_InitTypeDef gpio = {0};
    gpio.Pin = GPIO_PIN_6 | GPIO_PIN_7;
    gpio.Mode = GPIO_MODE_AF_OD;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF4_I2C1;
    HAL_GPIO_Init(GPIOB, &gpio);
}

/** @brief 初始化 PWM 并记录通道启动是否成功. */
static void motor_init(void) {
    Motor_Init();
    pwm_ok = Motor_IsReady();
    if (pwm_ok == 0U) {
        led_anomaly = 1U;
    }
}

/** @brief SW2 外部中断: 永久停止喂狗, 用于台架验证看门狗复位. */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
    if (GPIO_Pin == SW2_Pin) {
        wdg_pause = 1U;
    }
}

/** @brief 初始化外设, 自检与四个应用任务.
 *
 * 自检项: 168 MHz 主频, RTC 就绪, IWDG 实例, IMU WHO_AM_I, PWM 启动.
 * 任一失败置 LED 异常标志并影响控制故障判定.
 */
void App_TasksInit(void) {
    backup_init();
    reboot_count_init();
    reset_cause = reset_cause_text();
    AppCounters_Init();
    UartProtocol_Init();
    Attitude_Init();
    FlightFsm_Init(&flight);
    Pid_Init(&pid_roll, 0.4f, 2.0f, 0.0f, 0.2f, 1.5f);
    Pid_Init(&pid_pitch, 0.4f, 2.0f, 0.0f, 0.2f, 1.5f);
    Pid_Init(&pid_yaw, 0.8f, 4.0f, 0.0f, 0.03f, 0.2f);
    keys_init();
    state_head = 0U;
    state_tail = 0U;
    i2c_bus_pullup();
    motor_init();
    imu_status = MPU6050_Init(&hi2c1);
    i2c_failed = (imu_status != HAL_OK) ? 1U : 0U;
    bias_init();
    time_init();
    selftest_clock = (SystemCoreClock == 168000000U) ? 1U : 0U;
    selftest_rtc = (hrtc.State == HAL_RTC_STATE_READY) ? 1U : 0U;
    selftest_iwdg = (hiwdg.Instance == IWDG) ? 1U : 0U;
    comm_heartbeat_tick = xTaskGetTickCount();
    status_heartbeat_tick = comm_heartbeat_tick;
    if (imu_status != HAL_OK || selftest_clock == 0U || selftest_rtc == 0U || selftest_iwdg == 0U) {
        led_anomaly = 1U;
    }

    control_handle = osThreadCreate(osThread(Task_Control), NULL);
    comm_handle = osThreadCreate(osThread(Task_Comm), NULL);
    status_handle = osThreadCreate(osThread(Task_Status), NULL);
    log_handle = osThreadCreate(osThread(Task_Log), NULL);

    configASSERT(control_handle != NULL);
    configASSERT(comm_handle != NULL);
    configASSERT(status_handle != NULL);
    configASSERT(log_handle != NULL);
}

/** @brief 对称限幅. */
static float control_clamp(float value, float limit) {
    if (value > limit) {
        return limit;
    }
    if (value < -limit) {
        return -limit;
    }
    return value;
}

/** @brief 角度误差经 K_theta 与 +/-3.5 rad/s 限幅得到角速度指令. */
static float angle_rate_setpoint(float target, float measured) {
    return control_clamp(4.0f * Attitude_WrapPi(target - measured), 3.5f);
}

/** @brief 用 DWT 周期差换算控制任务耗时, 单位 0.1 ms. */
static uint16_t compute_control_time(uint32_t start_cycles) {
    uint32_t cycles = DWT->CYCCNT - start_cycles;
    return (uint16_t)(((uint64_t)cycles * 10000ULL) / SystemCoreClock);
}

/** @brief 判断当前状态是否需要输出控制量. */
static uint8_t flight_active(void) {
    switch (flight.state) {
    case FLIGHT_TAKEOFF:
    case FLIGHT_HOVER:
    case FLIGHT_FORWARD:
    case FLIGHT_BACKWARD:
    case FLIGHT_TURN_LEFT_FORWARD:
    case FLIGHT_TURN_RIGHT_FORWARD:
    case FLIGHT_LAND:
    case FLIGHT_MANUAL:
        return 1U;
    default:
        return 0U;
    }
}

/** @brief 方向状态使用状态机固定姿态/转向目标, 不被水平速度外环覆盖. */
static uint8_t flight_direction_state(void) {
    switch (flight.state) {
    case FLIGHT_FORWARD:
    case FLIGHT_BACKWARD:
    case FLIGHT_TURN_LEFT_FORWARD:
    case FLIGHT_TURN_RIGHT_FORWARD:
        return 1U;
    default:
        return 0U;
    }
}

/** @brief 200 Hz 控制任务.
 *
 * 顺序: 喂狗 -> 任务心跳与故障判定 -> 选择 HIL 或实物传感器 ->
 * 姿态估计 -> 设定超时 -> FSM -> 速度/高度外环 -> 姿态内环 ->
 * 混控 -> PWM -> 0x02 遥测 -> 计数.
 */
void App_TaskControl(void const* argument) {
    (void)argument;
    TickType_t last_wake = xTaskGetTickCount();
    const float dt = (float)APP_CONTROL_PERIOD_MS / 1000.0f;

    for (;;) {
        uint32_t start_cycles = DWT->CYCCNT;
        if (wdg_pause == 0U && control_fault == 0U) {
            HAL_IWDG_Refresh(&hiwdg);
        }

        uint32_t now_tick = xTaskGetTickCount();
        task_fault =
            ((now_tick - comm_heartbeat_tick) > 20U || (now_tick - status_heartbeat_tick) > 200U)
                ? 1U
                : 0U;
        comm_fault = ((int32_t)(comm_error_until - now_tick) > 0) ? 1U : 0U;
        if (task_fault != 0U) {
            fault_latched |= 0x20U;
        }

        /* 传感器选择: HIL 0x01 优先, 否则读板载 MPU6050. */
        Mpu6050Data sample;
        UartProtocolSensor sim_frame;
        uint8_t sensor_valid = 0U;
        if (UartProtocol_SimReady() != 0U && UartProtocol_GetSensor(&sim_frame) != 0U) {
            const int16_t raw[6] = {
                sim_frame.ax,
                sim_frame.ay,
                sim_frame.az,
                sim_frame.gx,
                sim_frame.gy,
                sim_frame.gz,
            };
            MPU6050_ConvertRaw(raw, 0U, &sample);
            sample.read_us = 0U;
            control_mode = 1U;
            sim_active = 1U;
            sensor_timeout = 0U;
            sensor_valid = 1U;
            imu_status = HAL_OK;
            i2c_failed = 0U;
            imu_fail_ms = 0U;
        } else {
            control_mode = 0U;
            if (sim_active != 0U && UartProtocol_GetSensorAgeMs() >= APP_SIM_TIMEOUT_MS) {
                sensor_timeout = 1U;
            }

            if (MPU6050_Read(&hi2c1, &sample) == HAL_OK) {
                float acc_norm =
                    sqrtf(sample.ax * sample.ax + sample.ay * sample.ay + sample.az * sample.az);
                if (acc_norm >= 1.0f) {
                    sensor_valid = 1U;
                    imu_status = HAL_OK;
                    i2c_failed = 0U;
                    imu_fail_ms = 0U;
                }
            }
            if (sensor_valid == 0U) {
                imu_fail_ms += APP_CONTROL_PERIOD_MS;
                imu_status = HAL_ERROR;
                i2c_failed = 1U;
                imu_error_count++;
            }
        }

        if (sensor_valid != 0U) {
            imu_data = sample;
            const float accel[3] = {imu_data.ax, imu_data.ay, imu_data.az};
            const float gyro[3] = {imu_data.gx, imu_data.gy, imu_data.gz};
            Attitude_Update(accel, gyro, dt);
            attitude = Attitude_GetEuler();
            UartProtocolAttitude pose_attitude;
            if (UartProtocol_GetAttitude(&pose_attitude) != 0U) {
                attitude.roll = 0.01f * (float)pose_attitude.roll_cdeg * 0.017453293f;
                attitude.pitch = 0.01f * (float)pose_attitude.pitch_cdeg * 0.017453293f;
                attitude.yaw = 0.01f * (float)pose_attitude.yaw_cdeg * 0.017453293f;
            }
            imu_read_us = imu_data.read_us;
        }
        if (i2c_failed != 0U) {
            fault_latched |= 0x08U;
        }

        UartProtocolSetpoint setpoint;
        uint8_t setpoint_valid = UartProtocol_GetSetpoint(&setpoint);
        if (UartProtocol_GetSetpointAgeMs() >= APP_SETPOINT_TIMEOUT_MS) {
            setpoint_valid = 0U;
        }
        setpoint_timeout = (flight.state != FLIGHT_DISARMED && setpoint_valid == 0U) ? 1U : 0U;

        uint8_t fault = 0U;
        if (control_mode == 0U && imu_fail_ms >= APP_IMU_FAIL_TIMEOUT_MS) {
            fault = 1U;
        }
        if (control_mode == 0U && calibration_valid == 0U) {
            fault = 1U;
        }
        if (selftest_clock == 0U || selftest_rtc == 0U || selftest_iwdg == 0U || pwm_ok == 0U) {
            fault = 1U;
        }
        if (task_fault != 0U || comm_fault != 0U || control_fault != 0U) {
            fault = 1U;
        }

        /* 状态机: 校验设定帧, 汇总故障, 迁移并锁存状态日志. */
        FlightState previous_state = flight.state;
        FlightFsm_Update(
            &flight,
            (setpoint_valid != 0U) ? setpoint.mode : 0U,
            &setpoint,
            setpoint_valid,
            fault,
            attitude.yaw,
            dt
        );
        if (flight.state != previous_state) {
            state_log_push(flight.state);
            vertical_integral = 0.0f;
            landing_still_s = 0.0f;
            velocity_integral_n = 0.0f;
            velocity_integral_e = 0.0f;
            if (flight.state == FLIGHT_TAKEOFF || flight.state == FLIGHT_HOVER) {
                UartProtocolPose pose_entry;
                if (UartProtocol_GetPose(&pose_entry) != 0U) {
                    altitude_ref_m = -0.01f * (float)pose_entry.z_cm;
                    if (flight.state == FLIGHT_TAKEOFF) {
                        altitude_ref_m += 1.0f;
                    }
                }
            }
        }
        if (previous_state == FLIGHT_FAILSAFE && flight.state == FLIGHT_DISARMED) {
            fault_latched = 0U;
        }

        float thrust_d = 0.0f;
        float tau_x = 0.0f;
        float tau_y = 0.0f;
        float tau_z = 0.0f;
        /* 外环: 速度/高度指令转为姿态与油门; 内环: 角度环与角速度环. */
        if (sensor_valid != 0U && fault == 0U && flight_active() != 0U) {
            float roll_d = flight.out.roll_d;
            float pitch_d = flight.out.pitch_d;
            float yaw_d = (flight.state == FLIGHT_MANUAL) ? attitude.yaw : flight.out.yaw_d;
            float throttle_us = flight.out.throttle_us;

            UartProtocolPose pose;
            if (UartProtocol_GetPose(&pose) != 0U) {
                const float h = -0.01f * (float)pose.z_cm;
                const float vx = 0.01f * (float)pose.vx_cms;
                const float vy = 0.01f * (float)pose.vy_cms;
                const float v_up = -0.01f * (float)pose.vz_cms;
                float vx_cmd = 0.0f;
                float vy_cmd = 0.0f;
                float a_up;

                const float speed = 0.01f * (float)setpoint.speed_cms;
                if (flight.state == FLIGHT_MANUAL) {
                    const float dir_n = (float)setpoint.dir_north;
                    const float dir_e = (float)setpoint.dir_east;
                    const float norm = sqrtf(dir_n * dir_n + dir_e * dir_e);
                    if (norm > 0.0f) {
                        vx_cmd = dir_n / norm * speed;
                        vy_cmd = dir_e / norm * speed;
                    }
                    const float v_up_cmd =
                        (float)setpoint.dir_up * 0.01f * (float)setpoint.speed_v_cms;
                    const float error = v_up_cmd - v_up;
                    vertical_integral = control_clamp(vertical_integral + 1.0f * error * dt, 2.0f);
                    a_up = 3.0f * error + vertical_integral;
                } else if (flight.state == FLIGHT_TAKEOFF) {
                    const float error = altitude_ref_m - h;
                    a_up = 2.0f * error - 3.0f * v_up;
                } else if (flight.state == FLIGHT_HOVER) {
                    const float error = altitude_ref_m - h;
                    vertical_integral = control_clamp(vertical_integral + 1.0f * error * dt, 2.0f);
                    a_up = 2.0f * error - 3.0f * v_up + vertical_integral;
                } else if (flight.state == FLIGHT_LAND) {
                    const float error = -0.35f - v_up;
                    vertical_integral = control_clamp(vertical_integral + 1.0f * error * dt, 2.0f);
                    a_up = 2.5f * error + vertical_integral;
                    if (h < 0.05f) {
                        a_up = -9.8f;
                        FlightFsm_Disarm(&flight);
                    } else if (fabsf(v_up) < 0.08f) {
                        landing_still_s += dt;
                        if (landing_still_s > 0.3f) {
                            a_up = -9.8f;
                            FlightFsm_Disarm(&flight);
                        }
                    } else {
                        landing_still_s = 0.0f;
                    }
                } else {
                    vertical_integral = 0.0f;
                    a_up = -2.0f * v_up;
                }

                if (flight_direction_state() == 0U) {
                    if (flight.state == FLIGHT_MANUAL) {
                        velocity_integral_n =
                            control_clamp(velocity_integral_n + 0.5f * (vx_cmd - vx) * dt, 0.8f);
                        velocity_integral_e =
                            control_clamp(velocity_integral_e + 0.5f * (vy_cmd - vy) * dt, 0.8f);
                    } else {
                        velocity_integral_n = 0.0f;
                        velocity_integral_e = 0.0f;
                    }
                    const float a_north = 0.8f * (vx_cmd - vx) + velocity_integral_n;
                    const float a_east = 0.8f * (vy_cmd - vy) + velocity_integral_e;
                    pitch_d = control_clamp(-a_north / 9.8f, 0.1745f);
                    roll_d = control_clamp(a_east / 9.8f, 0.1745f);
                } else {
                    velocity_integral_n = 0.0f;
                    velocity_integral_e = 0.0f;
                }
                throttle_us = 1606.4f + 31.0f * a_up;
                if (a_up <= -9.0f) {
                    throttle_us = 1000.0f;
                }
                if (throttle_us < 1000.0f) {
                    throttle_us = 1000.0f;
                } else if (throttle_us > 2000.0f) {
                    throttle_us = 2000.0f;
                }
            }

            float roll_rate_d = angle_rate_setpoint(roll_d, attitude.roll);
            float pitch_rate_d = angle_rate_setpoint(pitch_d, attitude.pitch);
            float yaw_rate_d = angle_rate_setpoint(yaw_d, attitude.yaw);
            tau_x = Pid_Update(&pid_roll, roll_rate_d, imu_data.gx, dt);
            tau_y = Pid_Update(&pid_pitch, pitch_rate_d, imu_data.gy, dt);
            tau_z = Pid_Update(&pid_yaw, yaw_rate_d, imu_data.gz, dt);
            thrust_d = Mixer_ThrottleToThrust(throttle_us);
        } else {
            vertical_integral = 0.0f;
            velocity_integral_n = 0.0f;
            velocity_integral_e = 0.0f;
            Pid_Reset(&pid_roll);
            Pid_Reset(&pid_pitch);
            Pid_Reset(&pid_yaw);
        }

        /* 混控与输出: 总推力/力矩分配到四电机, 换算脉宽并记录控制耗时. */
        Mixer_Mix(thrust_d, tau_x, tau_y, tau_z, &mixer_output);
        for (uint32_t i = 0U; i < 4U; i++) {
            pwm_us[i] = (uint16_t)lroundf(Mixer_ThrustToPulse(mixer_output.thrust[i]));
        }
        Motor_SetPulseUs(pwm_us);
        control_time_100us = compute_control_time(start_cycles);
        control_fault = (control_time_100us > 40U) ? 1U : 0U;
        if (control_fault != 0U) {
            control_overrun_count++;
            fault_latched |= 0x20U;
        }

        UartProtocol_SendTelemetry(pwm_us, control_mode, status_flags(), control_time_100us);
        AppCounters_Increment(APP_COUNTER_FAST);
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(APP_CONTROL_PERIOD_MS));
    }
}

/** @brief 1 kHz 通信任务: 解析 USART6 接收帧并推进发送队列. */
void App_TaskComm(void const* argument) {
    (void)argument;
    TickType_t last_wake = xTaskGetTickCount();
    UartProtocolStats last_stats = {0};

    for (;;) {
        UartProtocol_Process();
        UartProtocol_ProcessTx();
        UartProtocolStats stats = UartProtocol_GetStats();
        if (stats.checksum_error != last_stats.checksum_error ||
            stats.overflow != last_stats.overflow || stats.tx_drop != last_stats.tx_drop) {
            comm_error_until = xTaskGetTickCount() + 1000U;
        }
        last_stats = stats;
        comm_heartbeat_tick = xTaskGetTickCount();
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(APP_COMM_PERIOD_MS));
    }
}

/** @brief 50 ms 状态任务: 按键扫描, LED 心跳, 100 ms 慢循环与 0x04 状态帧. */
void App_TaskStatus(void const* argument) {
    (void)argument;
    TickType_t last_wake = xTaskGetTickCount();
    uint32_t slow_divider = 0U;

    for (;;) {
        keys_scan();
        led_update(1U);
        slow_divider++;
        if (slow_divider >= APP_SLOW_DIVIDER) {
            slow_divider = 0U;
            AppCounters_Increment(APP_COUNTER_SLOW);
            UartProtocol_SendStatus((uint8_t)flight.state, status_flags());
        }
        status_heartbeat_tick = xTaskGetTickCount();
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(APP_STATUS_PERIOD_MS));
    }
}

/** @brief 1 s 日志任务: 启动横幅, 按键/状态事件, 5 s 汇总与 RTC 保存. */
void App_TaskLog(void const* argument) {
    (void)argument;
    TickType_t last_wake = xTaskGetTickCount();
    static char line[APP_LOG_LINE];
    uint8_t booted = 0U;
    uint32_t summary_divider = 0U;

    for (;;) {
        char time_text[32];
        timestamp(time_text, sizeof(time_text));

        if (booted == 0U) {
            long bias_z = (long)lroundf(MPU6050_GetGyroBiasZ());
            int length = snprintf(
                line,
                sizeof(line),
                "[BOOT] %s rst=%s fw=%s proto=%u clk=%u rtc=%u iwdg=%u imu=%u cal=%u "
                "pwm=%u bz=%ld boot=%lu enter main loop\r\n",
                time_text,
                reset_cause,
                APP_FIRMWARE_VERSION,
                APP_PROTOCOL_VERSION,
                selftest_clock,
                selftest_rtc,
                selftest_iwdg,
                (imu_status == HAL_OK) ? 1U : 0U,
                calibration_valid,
                pwm_ok,
                bias_z,
                (unsigned long)reboot_count
            );
            log_line(line, length);
            booted = 1U;
        }

        AppLedEvent led_event;
        while (led_log_pop(&led_event) != 0U) {
            int length = snprintf(
                line,
                sizeof(line),
                "[LED] t=%lums level=%u period_ms=%u\r\n",
                (unsigned long)led_event.tick_ms,
                (unsigned)led_event.level,
                (unsigned)led_event.period_ms
            );
            log_line(line, length);
        }

        AppKeyEvent event;
        while (event_pop(&event) != 0U) {
            int length;
            if (event.valid != 0U) {
                length = snprintf(
                    line,
                    sizeof(line),
                    "[KEY] 20%02u-%02u-%02u %02u:%02u:%02u.%03u %s %s\r\n",
                    bcd_to_u8(event.year),
                    bcd_to_u8(event.month),
                    bcd_to_u8(event.date),
                    bcd_to_u8(event.hour),
                    bcd_to_u8(event.minute),
                    bcd_to_u8(event.second),
                    (unsigned)event.ms,
                    key_names[event.key],
                    event.pressed != 0U ? "press" : "release"
                );
            } else {
                length = snprintf(
                    line,
                    sizeof(line),
                    "[KEY] t=%lus %s %s\r\n",
                    (unsigned long)(xTaskGetTickCount() / configTICK_RATE_HZ),
                    key_names[event.key],
                    event.pressed != 0U ? "press" : "release"
                );
            }
            log_line(line, length);
        }

        FlightState logged_state;
        while (state_log_pop(&logged_state) != 0U) {
            int length = snprintf(
                line,
                sizeof(line),
                "[FSM] %s %s\r\n",
                time_text,
                FlightFsm_StateName(logged_state)
            );
            log_line(line, length);
        }

        AppCounters_Increment(APP_COUNTER_SECOND);
        summary_divider++;
        if (summary_divider >= APP_SUMMARY_DIVIDER) {
            summary_divider = 0U;
            uint16_t counters[APP_COUNTER_COUNT];
            AppCounters_Snapshot(counters);
            UartProtocolStats stats = UartProtocol_GetStats();
            long ax_mg = (long)lroundf(imu_data.ax * 1000.0f / 9.80665f);
            long ay_mg = (long)lroundf(imu_data.ay * 1000.0f / 9.80665f);
            long az_mg = (long)lroundf(imu_data.az * 1000.0f / 9.80665f);
            long gx_mdps = (long)lroundf(imu_data.gx * 57295.7795f);
            long gy_mdps = (long)lroundf(imu_data.gy * 57295.7795f);
            long gz_mdps = (long)lroundf(imu_data.gz * 57295.7795f);
            int length = snprintf(
                line,
                sizeof(line),
                "[STAT] %s fast=%u slow=%u sec=%u tx=%u rx=%u "
                "chk=%lu lost=%lu ovf=%lu drop=%lu ierr=%lu "
                "state=%u pwm=%u/%u/%u/%u tsk=%u cm=%u ovr=%lu "
                "ax=%ld ay=%ld az=%ld gx=%ld gy=%ld gz=%ld "
                "r=%ld p=%ld y=%ld us=%lu\r\n",
                time_text,
                counters[APP_COUNTER_FAST],
                counters[APP_COUNTER_SLOW],
                counters[APP_COUNTER_SECOND],
                counters[APP_COUNTER_TX],
                counters[APP_COUNTER_RX],
                (unsigned long)stats.checksum_error,
                (unsigned long)stats.lost,
                (unsigned long)stats.overflow,
                (unsigned long)stats.tx_drop,
                (unsigned long)imu_error_count,
                (unsigned)flight.state,
                (unsigned)pwm_us[0],
                (unsigned)pwm_us[1],
                (unsigned)pwm_us[2],
                (unsigned)pwm_us[3],
                (unsigned)task_fault,
                (unsigned)comm_fault,
                (unsigned long)control_overrun_count,
                ax_mg,
                ay_mg,
                az_mg,
                gx_mdps,
                gy_mdps,
                gz_mdps,
                (long)(attitude.roll * 57295.7795f),
                (long)(attitude.pitch * 57295.7795f),
                (long)(attitude.yaw * 57295.7795f),
                (unsigned long)imu_read_us
            );
            log_line(line, length);
        }

        time_save();
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(APP_LOG_PERIOD_MS));
    }
}

/** @brief FreeRTOS 栈溢出钩子: 输出任务名后停中断死循环. */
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
