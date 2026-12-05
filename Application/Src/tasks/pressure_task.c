/**
  * @file    pressure_task.c
  * @brief   MS5837 深度与水温采集
  * @note    入口函数 Pressure_Task 由 CubeMX 在 MX_FREERTOS_Init() 中以 osThreadNew 创建，
  *          函数名必须与 .ioc 的 Entry Function 逐字一致（As external 约定）。
  *          队列由 CubeMX 统一创建，本任务只使用句柄，严禁再次 osMessageQueueNew。
  */
#include "pressure_task.h"
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "app_config.h"
#include "app_queues.h"
#include "app_types.h"
#include "app_rov.h"

void Pressure_Task(void *argument)
{
    (void)argument;
    uint32_t tick = osKernelGetTickCount();
    PressureMsg_t msg = {0};

    for (;;)
    {

        /* TODO: 读 D1(压力)/D2(温度) → PROM 二阶补偿 → 绝对压力 */
        /* TODO: depth = 压力换算值 - D_Base（D_Base 在传感器露出水面时锁定） */
        /* TODO: msg.temp / msg.depth / msg.connect_sta 填好 */
        (void)xQueueOverwrite(PressureMessageQueueHandle, &msg);
        tick += PERIOD_PRESSURE_MS;
        osDelayUntil(tick);
    }
}
