/**
  * @file    ano_write_task.c
  * @brief   ANO 参数写入 Flash（低优先级）
  * @note    入口函数 AnoWrite_Task 由 CubeMX 在 MX_FREERTOS_Init() 中以 osThreadNew 创建，
  *          函数名必须与 .ioc 的 Entry Function 逐字一致（As external 约定）。
  *          队列由 CubeMX 统一创建，本任务只使用句柄，严禁再次 osMessageQueueNew。
  */
#include "ano_write_task.h"
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "app_config.h"
#include "app_queues.h"
#include "app_types.h"
#include "app_rov.h"

void AnoWrite_Task(void *argument)
{
    (void)argument;
    uint32_t tick = osKernelGetTickCount();

    for (;;)
    {

        /* TODO: 等待参数写请求；扇区擦除耗时长，必须在此低优先级任务里做 */
        tick += PERIOD_ANO_MS;
        osDelayUntil(tick);
    }
}
