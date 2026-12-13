/**
 * @file app_counters.h
 * @brief 0-9999 回绕的运行计数器.
 *
 * 计数对象: 快循环, 慢循环, 秒循环, 发送报文, 接收正确报文. 读取与自增
 * 均在任务上下文使用, 供 0x04 慢循环状态帧与 USART1 5 s 汇总使用.
 */

#ifndef APP_COUNTERS_H
#define APP_COUNTERS_H

#include <stdint.h>

typedef enum {
    APP_COUNTER_FAST = 0,
    APP_COUNTER_SLOW,
    APP_COUNTER_SECOND,
    APP_COUNTER_TX,
    APP_COUNTER_RX,
    APP_COUNTER_COUNT
} AppCounterId;

void AppCounters_Init(void);
void AppCounters_Increment(AppCounterId id);
uint16_t AppCounters_Get(AppCounterId id);
void AppCounters_Snapshot(uint16_t out[APP_COUNTER_COUNT]);

#endif
