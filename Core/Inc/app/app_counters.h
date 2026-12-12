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
