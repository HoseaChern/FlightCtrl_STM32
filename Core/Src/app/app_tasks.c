/**
 * @file app_tasks.c
 * @brief 应用任务与 M3 基础运行功能.
 *
 * 分层约束:
 * 1. CubeMX 生成区不手工修改, 任务创建与入口挂接全部放在 USER CODE 区.
 * 2. 周期任务使用 vTaskDelayUntil, 周期不累加执行时间.
 * 3. 控制周期默认 5 ms, 可在 app_config.h 中改为 10 ms.
 */

#include "app/app_tasks.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "FreeRTOS.h"
#include "app/app_config.h"
#include "app/app_counters.h"
#include "app/control/attitude.h"
#include "app/drivers/mpu6050.h"
#include "app/protocol/uart_protocol.h"
#include "i2c.h"
#include "iwdg.h"
#include "main.h"
#include "rtc.h"
#include "task.h"
#include "tim.h"
#include "usart.h"

#define APP_STACK_CONTROL_WORDS 512U
#define APP_STACK_COMM_WORDS 192U
#define APP_STACK_STATUS_WORDS 128U
#define APP_STACK_LOG_WORDS 256U

#define APP_KEY_COUNT 3U
#define APP_KEY_DEBOUNCE_SAMPLES 2U
#define APP_EVENT_QUEUE_SIZE 8U
#define APP_LOG_LINE 320U
#define APP_TIME_MAGIC 0x5A5AU
#define APP_BIAS_MAGIC 0xB1A5U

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

static osThreadId status_handle;
static osThreadId control_handle;
static osThreadId comm_handle;
static osThreadId log_handle;

static Mpu6050Data imu_data;
static AttitudeEuler attitude;
static uint32_t imu_read_us;
static HAL_StatusTypeDef imu_status;

static volatile uint8_t led_anomaly;
static uint8_t key_stable[APP_KEY_COUNT];
static uint8_t key_count[APP_KEY_COUNT];
static uint8_t calibration_valid;
static uint8_t pwm_ok;
static const char* reset_cause = "OTHER";
static uint32_t imu_error_count;

static AppKeyEvent event_queue[APP_EVENT_QUEUE_SIZE];
static volatile uint8_t event_head;
static volatile uint8_t event_tail;

osThreadDef(Task_Control, App_TaskControl, osPriorityRealtime, 0, APP_STACK_CONTROL_WORDS);
osThreadDef(Task_Comm, App_TaskComm, osPriorityHigh, 0, APP_STACK_COMM_WORDS);
osThreadDef(Task_Status, App_TaskStatus, osPriorityNormal, 0, APP_STACK_STATUS_WORDS);
osThreadDef(Task_Log, App_TaskLog, osPriorityBelowNormal, 0, APP_STACK_LOG_WORDS);

static const uint16_t key_pins[APP_KEY_COUNT] = {SW1_Pin, SW2_Pin, SW3_Pin};
static GPIO_TypeDef* const key_ports[APP_KEY_COUNT] = {SW1_GPIO_Port, SW2_GPIO_Port, SW3_GPIO_Port};
static const char* const key_names[APP_KEY_COUNT] = {"SW1", "SW2", "SW3"};

static uint8_t key_pressed(uint32_t index) {
    return (uint8_t)(HAL_GPIO_ReadPin(key_ports[index], key_pins[index]) == GPIO_PIN_RESET);
}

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

static uint8_t event_pop(AppKeyEvent* event) {
    if (event_head == event_tail) {
        return 0U;
    }
    *event = event_queue[event_tail];
    event_tail = (uint8_t)((event_tail + 1U) % APP_EVENT_QUEUE_SIZE);
    return 1U;
}

static void keys_init(void) {
    event_head = 0U;
    event_tail = 0U;
    for (uint32_t i = 0U; i < APP_KEY_COUNT; i++) {
        key_stable[i] = key_pressed(i);
        key_count[i] = 0U;
    }
}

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

static void led_update(uint32_t status_ticks) {
    static uint32_t led_ticks;
    uint32_t half = (led_anomaly != 0U) ? 5U : 10U;
    led_ticks += status_ticks;
    if (led_ticks >= half) {
        led_ticks = 0U;
        HAL_GPIO_TogglePin(LED1_GPIO_Port, LED1_Pin);
    }
}

static uint8_t status_flags(void) {
    uint8_t flags = 0U;
    if (imu_status != HAL_OK) {
        flags |= 0x08U;
    }
    if (led_anomaly != 0U) {
        flags |= 0x10U;
    }
    if (calibration_valid == 0U) {
        flags |= 0x40U;
    }
    return flags;
}

static uint8_t bcd_to_u8(uint8_t value) {
    return (uint8_t)(((value >> 4U) * 10U) + (value & 0x0FU));
}

static void backup_init(void) {
    __HAL_RCC_PWR_CLK_ENABLE();
    HAL_PWR_EnableBkUpAccess();
}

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

static void log_line(const char* line, int length) {
    if (length <= 0) {
        return;
    }
    if (length >= (int)APP_LOG_LINE) {
        length = (int)APP_LOG_LINE - 1;
    }
    (void)HAL_UART_Transmit(&huart1, (uint8_t*)line, (uint16_t)length, 100U);
}

static void i2c_bus_pullup(void) {
    GPIO_InitTypeDef gpio = {0};
    gpio.Pin = GPIO_PIN_6 | GPIO_PIN_7;
    gpio.Mode = GPIO_MODE_AF_OD;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF4_I2C1;
    HAL_GPIO_Init(GPIOB, &gpio);
}

static void pwm_idle_init(void) {
    pwm_ok = 1U;
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, 500U);
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_2, 500U);
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, 500U);
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_4, 500U);
    if (HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1) != HAL_OK ||
        HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_2) != HAL_OK ||
        HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_3) != HAL_OK ||
        HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_4) != HAL_OK) {
        pwm_ok = 0U;
        led_anomaly = 1U;
    }
}

void App_TasksInit(void) {
    backup_init();
    reset_cause = reset_cause_text();
    AppCounters_Init();
    UartProtocol_Init();
    Attitude_Init();
    keys_init();
    i2c_bus_pullup();
    pwm_idle_init();
    imu_status = MPU6050_Init(&hi2c1);
    bias_init();
    time_init();
    if (imu_status != HAL_OK) {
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

void App_TaskControl(void const* argument) {
    (void)argument;
    TickType_t last_wake = xTaskGetTickCount();

    for (;;) {
        HAL_IWDG_Refresh(&hiwdg);
        if (MPU6050_Read(&hi2c1, &imu_data) == HAL_OK) {
            float acc_norm = sqrtf(
                imu_data.ax * imu_data.ax + imu_data.ay * imu_data.ay + imu_data.az * imu_data.az
            );
            if (acc_norm < 1.0f) {
                imu_status = HAL_ERROR;
                imu_error_count++;
            } else {
                const float accel[3] = {imu_data.ax, imu_data.ay, imu_data.az};
                const float gyro[3] = {imu_data.gx, imu_data.gy, imu_data.gz};
                Attitude_Update(accel, gyro, (float)APP_CONTROL_PERIOD_MS / 1000.0f);
                attitude = Attitude_GetEuler();
                imu_read_us = imu_data.read_us;
                imu_status = HAL_OK;
            }
        } else {
            imu_status = HAL_ERROR;
            imu_error_count++;
        }
        UartProtocol_SendTelemetry(status_flags());
        AppCounters_Increment(APP_COUNTER_FAST);
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(APP_CONTROL_PERIOD_MS));
    }
}

void App_TaskComm(void const* argument) {
    (void)argument;
    TickType_t last_wake = xTaskGetTickCount();

    for (;;) {
        UartProtocol_Process();
        UartProtocol_ProcessTx();
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(APP_COMM_PERIOD_MS));
    }
}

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
            UartProtocol_SendStatus(0U, status_flags());
        }
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(APP_STATUS_PERIOD_MS));
    }
}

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
                "[BOOT] %s rst=%s fw=%s proto=%u imu=%d cal=%u pwm=%u bz=%ld enter main loop\r\n",
                time_text,
                reset_cause,
                APP_FIRMWARE_VERSION,
                APP_PROTOCOL_VERSION,
                (int)imu_status,
                calibration_valid,
                pwm_ok,
                bias_z
            );
            log_line(line, length);
            booted = 1U;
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
