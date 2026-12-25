/**
  * @file    app_rov.c
  * @brief   全局运行状态对象实现。
  */
#include "app_rov.h"
#include "app_queues.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

static RovStatus_t s_rov_status;
volatile RovHealth_t g_rov_health;

void App_RovInit(void)
{
    memset(&s_rov_status, 0, sizeof(s_rov_status));
    s_rov_status.Warning = Rovinit;

}

/* 仅保护几个状态字的读改写，临界区内不调用可能阻塞的 API。 */
void App_RovLock(void) { taskENTER_CRITICAL(); }
void App_RovUnlock(void) { taskEXIT_CRITICAL(); }

RovStatus_t *App_RovGet(void)
{
    return &s_rov_status;
}

uint16_t App_RovGetStatus(void)
{
    App_RovLock();
    uint16_t result = s_rov_status.Status;
    App_RovUnlock();
    return result;
}

void App_RovSetStatus(uint16_t status)
{
    App_RovLock();
    s_rov_status.Status |= status;
    App_RovUnlock();
}

void App_RovResetStatus(uint16_t status)
{
    App_RovLock();
    s_rov_status.Status &= (uint16_t)~status;
    App_RovUnlock();
}

void App_RovSetWarning(uint8_t warning)
{
    App_RovLock();
    s_rov_status.Warning = warning;
    App_RovUnlock();
}
