/**
  * @file    ledout_task.c
  * @brief   2 路探照灯 PWM
  * @note    入口函数 LedOutTaskFunction 由 CubeMX 在 MX_FREERTOS_Init() 中以 osThreadNew 创建，
  *          函数名必须与 .ioc 的 Entry Function 逐字一致（As external 约定）。
  *          队列由 CubeMX 统一创建，本任务只使用句柄，严禁再次 osMessageQueueNew。
  */
#include "ledout_task.h"
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "app_config.h"
#include "app_queues.h"
#include "app_types.h"
#include "app_rov.h"
#include "bsp_pwm.h"

void LedOutTaskFunction(void *argument)
{
    (void)argument;
    uint32_t tick = osKernelGetTickCount();
    RovControl_t ctrl = {0};

    for (;;)
    {

        (void)xQueuePeek(RovControlQueueHandle, &ctrl, 0);

        /* Led0/Led1 为 0~100 的亮度百分比 */
        BSP_PWM_SetLight(0U, ctrl.Led0);
        BSP_PWM_SetLight(1U, ctrl.Led1);
        tick += PERIOD_LEDOUT_MS;
        osDelayUntil(tick);
    }
}
