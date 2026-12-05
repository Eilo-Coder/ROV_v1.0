/**
  * @file    ano_receive_task.c
  * @brief   ANO 协议接收与解码
  * @note    入口函数 AnoReceive_Task 由 CubeMX 在 MX_FREERTOS_Init() 中以 osThreadNew 创建，
  *          函数名必须与 .ioc 的 Entry Function 逐字一致（As external 约定）。
  *          队列由 CubeMX 统一创建，本任务只使用句柄，严禁再次 osMessageQueueNew。
  */
#include "ano_receive_task.h"
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "app_config.h"
#include "app_queues.h"
#include "app_types.h"
#include "app_rov.h"

void AnoReceive_Task(void *argument)
{
    (void)argument;
    uint32_t tick = osKernelGetTickCount();

    for (;;)
    {

        /* TODO: 从网络/串口取帧，校验 0xAAAA 帧头与附加和 */
        /* TODO: 解析遥控通道并 xQueueOverwrite(AnoRemoteRxQueueHandle, ...) */
        tick += PERIOD_ANO_MS;
        osDelayUntil(tick);
    }
}
