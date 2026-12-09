/**
  * @file    ano_write_task.c
  * @brief   ANO 参数写入 Flash（低优先级）
  * @note    入口函数 AnoWriteTaskFunction 由 CubeMX 在 MX_FREERTOS_Init() 中以 osThreadNew 创建，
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

void AnoWriteTaskFunction(void *argument)
{
    (void)argument;
    uint32_t tick = osKernelGetTickCount();

    /* 本任务当前为空转：参数在线修改与掉电保存不在实现范围内，
       参数写请求帧被 AnoDT_Parse 忽略，不会写入任何存储。 */
    for (;;)
    {
        tick += PERIOD_ANO_MS;
        osDelayUntil(tick);
    }
}
