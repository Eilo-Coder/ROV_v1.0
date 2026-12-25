#ifndef APP_PERIOD_H
#define APP_PERIOD_H
#include "cmsis_os2.h"
#include "FreeRTOS.h"

_Static_assert(configTICK_RATE_HZ == 1000U, "ROV task periods require 1 ms ticks");

/* 错过截止点时跳过欠拍，至少阻塞一个 tick，避免高优先级任务连续补跑。 */
static inline void App_WaitNext(uint32_t *tick, uint32_t period)
{
    *tick += period;
    if (osDelayUntil(*tick) != osOK)
    {
        osDelay(1U);
        *tick = osKernelGetTickCount();
    }
}
#endif
