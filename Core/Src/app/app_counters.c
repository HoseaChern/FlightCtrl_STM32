/**
 * @file app_counters.c
 * @brief 0-9999 回绕运行计数器实现.
 *
 * 计数器只由任务上下文修改, 通过快照接口供 0x04 报文与 USART1 汇总读取.
 * 计数到 9999 后回到 0, 与协议中的计数范围一致.
 */

#include "app/app_counters.h"

#define APP_COUNTER_MOD 10000U

static volatile uint16_t counters[APP_COUNTER_COUNT];

/** @brief 清零全部计数器, 在任务启动前调用. */
void AppCounters_Init(void) {
    for (uint32_t i = 0U; i < APP_COUNTER_COUNT; i++) {
        counters[i] = 0U;
    }
}

/** @brief 指定计数器加一, 越界索引忽略, 到达 10000 后回绕到 0. */
void AppCounters_Increment(AppCounterId id) {
    if ((uint32_t)id >= APP_COUNTER_COUNT) {
        return;
    }
    uint16_t value = (uint16_t)(counters[id] + 1U);
    if (value >= APP_COUNTER_MOD) {
        value = 0U;
    }
    counters[id] = value;
}

/** @brief 读取单个计数器, 越界索引返回 0. */
uint16_t AppCounters_Get(AppCounterId id) {
    if ((uint32_t)id >= APP_COUNTER_COUNT) {
        return 0U;
    }
    return counters[id];
}

/** @brief 复制全部计数器, 用于组帧时获得同一时刻的一致快照. */
void AppCounters_Snapshot(uint16_t out[APP_COUNTER_COUNT]) {
    for (uint32_t i = 0U; i < APP_COUNTER_COUNT; i++) {
        out[i] = counters[i];
    }
}
