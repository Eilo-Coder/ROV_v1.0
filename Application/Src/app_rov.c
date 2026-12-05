/**
  * @file    app_rov.c
  * @brief   全局运行状态对象实现。
  */
#include "app_rov.h"
#include "app_queues.h"
#include "cmsis_os2.h"
#include <string.h>

static RovStatus_t s_rov_status;
static osMutexId_t s_rov_mutex;

void App_RovInit(void)
{
    memset(&s_rov_status, 0, sizeof(s_rov_status));
    s_rov_status.Warning = Rovinit;

    if (s_rov_mutex == NULL)
    {
        s_rov_mutex = osMutexNew(NULL);
    }
}

void App_RovLock(void)
{
    if (s_rov_mutex != NULL)
    {
        (void)osMutexAcquire(s_rov_mutex, 10U);
    }
}

void App_RovUnlock(void)
{
    if (s_rov_mutex != NULL)
    {
        (void)osMutexRelease(s_rov_mutex);
    }
}

RovStatus_t *App_RovGet(void)
{
    return &s_rov_status;
}

uint16_t App_RovGetStatus(void)
{
    return s_rov_status.Status;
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
