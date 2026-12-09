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

    /* 本次移植范围只含"遥控接收 + 基础遥测"，参数在线修改/掉电保存未移植
       （旧工程 Ano_Parameter.c 依赖 Flash 存储驱动与整套 PID 参数表）。
       任务由 CubeMX 创建，保留空转即可；参数写请求帧目前被 AnoDT_Parse 忽略，
       不会误写任何东西。 */
    for (;;)
    {
        tick += PERIOD_ANO_MS;
        osDelayUntil(tick);
    }
}
