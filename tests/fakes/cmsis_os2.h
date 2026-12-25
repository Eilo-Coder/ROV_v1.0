#pragma once
#include <stdint.h>
extern uint32_t now;
static inline uint32_t osKernelGetTickCount(void) {return now;}
typedef void *osMutexId_t;
typedef void *osMessageQueueId_t;
enum {osOK = 0};
static inline int osDelayUntil(uint32_t t) {
    if ((int32_t)(t-now) <= 0) return -1;
    now = t;
    return osOK;
}
static inline void osDelay(uint32_t t) {now += t;}
