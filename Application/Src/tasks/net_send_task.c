/**
  * @file    net_send_task.c
  * @brief   W5500 收发调度
  * @note    入口函数 StartNetSendTaskFunction 由 CubeMX 在 MX_FREERTOS_Init() 中以 osThreadNew 创建，
  *          函数名必须与 .ioc 的 Entry Function 逐字一致（As external 约定）。
  *          队列由 CubeMX 统一创建，本任务只使用句柄，严禁再次 osMessageQueueNew。
  */
#include "net_send_task.h"
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "app_config.h"
#include "app_queues.h"
#include "app_types.h"
#include "app_rov.h"

void StartNetSendTaskFunction(void *argument)
{
    (void)argument;
    uint32_t tick = osKernelGetTickCount();

    for (;;)
    {

        /* TODO: 轮询 5 个 socket：ANO / SDK1 / SDK2 / Remote / Ground */
        /* TODO: 共用 wizRecv 缓冲，访问前必须持有 wiz_mutexHandle */
        /* 注意：函数名沿用 CubeMX 现状；建议改回 StartNetSendTask 与原工程一致 */
        tick += PERIOD_NET_MS;
        osDelayUntil(tick);
    }
}
