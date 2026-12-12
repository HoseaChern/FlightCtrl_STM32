#include "app/app_counters.h"

#define APP_COUNTER_MOD 10000U

static volatile uint16_t counters[APP_COUNTER_COUNT];

void AppCounters_Init(void) {
    for (uint32_t i = 0U; i < APP_COUNTER_COUNT; i++) {
        counters[i] = 0U;
    }
}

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

uint16_t AppCounters_Get(AppCounterId id) {
    if ((uint32_t)id >= APP_COUNTER_COUNT) {
        return 0U;
    }
    return counters[id];
}

void AppCounters_Snapshot(uint16_t out[APP_COUNTER_COUNT]) {
    for (uint32_t i = 0U; i < APP_COUNTER_COUNT; i++) {
        out[i] = counters[i];
    }
}
