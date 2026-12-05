/**
  * @file    move_task.c
  * @brief   四轴 PID 闭环 + 推进器混控 + DShot 输出
  * @note    入口函数 Move_Task 由 CubeMX 在 MX_FREERTOS_Init() 中以 osThreadNew 创建，
  *          函数名必须与 .ioc 的 Entry Function 逐字一致（As external 约定）。
  *          队列由 CubeMX 统一创建，本任务只使用句柄，严禁再次 osMessageQueueNew。
  */
#include "move_task.h"
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "app_config.h"
#include "app_queues.h"
#include "app_types.h"
#include "app_rov.h"

void Move_Task(void *argument)
{
    (void)argument;
    uint32_t tick = osKernelGetTickCount();
    RovControl_t  ctrl  = {0};
    ImuMsg_t      imu   = {0};
    PressureMsg_t depth = {0};
    int16_t       propeller[8] = {0};

    for (;;)
    {

        (void)xQueuePeek(RovControlQueueHandle, &ctrl, 0);
        (void)xQueuePeek(ImuMessageQueueHandle, &imu, 0);
        (void)xQueuePeek(PressureMessageQueueHandle, &depth, 0);

        /* TODO: 定深边界保护（目标钳位 + 到界方向抑制），常量见 app_config.h */
        /* TODO: Depth / Yaw / Pitch / Roll 四个 PID_Calc（注意 PID_Calc 不乘 dt） */
        /* TODO: 按 WBROVTYPEXE 混控到 8 路；未解锁时清零并 PID_clear */
        /* TODO: BSP 层 DShot 输出 propeller[0..7] */
        (void)propeller;
        (void)ctrl;
        (void)imu;
        (void)depth;
        tick += PERIOD_MOVE_MS;
        osDelayUntil(tick);
    }
}
