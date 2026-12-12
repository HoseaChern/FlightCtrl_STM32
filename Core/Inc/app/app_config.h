#ifndef APP_CONFIG_H
#define APP_CONFIG_H

/* 任务周期, 单位 ms. 控制周期可在 5 ms 与 10 ms 之间选择. */
#define APP_CONTROL_PERIOD_MS 5U
#define APP_COMM_PERIOD_MS 1U
#define APP_STATUS_PERIOD_MS 50U
#define APP_LOG_PERIOD_MS 1000U

/* 50 ms 状态任务的分频. */
#define APP_SLOW_DIVIDER 2U
#define APP_SUMMARY_DIVIDER 5U

/* 版本号, 用于启动横幅与 5 s 汇总. */
#define APP_FIRMWARE_VERSION "0.3.0"
#define APP_PROTOCOL_VERSION 1U

#endif
