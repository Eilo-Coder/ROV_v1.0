/**
  * @file    ano_send_task.c
  * @brief   ANO 遥测组帧与发送
  * @note    入口函数 AnoSend_Task 由 CubeMX 在 MX_FREERTOS_Init() 中以 osThreadNew 创建，
  *          函数名必须与 .ioc 的 Entry Function 逐字一致（As external 约定）。
  *          队列由 CubeMX 统一创建，本任务只使用句柄，严禁再次 osMessageQueueNew。
  */
#include "ano_send_task.h"
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "app_config.h"
#include "app_queues.h"
#include "app_types.h"
#include "app_rov.h"

void AnoSend_Task(void *argument)
{
    (void)argument;
    uint32_t tick = osKernelGetTickCount();
    RovStatus_t status = {0};

    for (;;)
    {

        /* TODO: 从 RovStatusQueue 取状态快照，组 ANO 帧 */
        (void)xQueuePeek(RovStatusQueueHandle, &status, 0);
        /* TODO: 投递到 netAnoTxQueueHandle */
        tick += 500U;
        osDelayUntil(tick);
    }
}
