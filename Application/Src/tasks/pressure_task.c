/* 失败也发布离线状态，避免定深沿用过期的最后一帧。 */
#include "pressure_task.h"
#include "app_period.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"
#include "app_config.h"
#include "app_queues.h"
#include "app_types.h"
#include "app_rov.h"
#include "MS5837.h"

void PressureTaskFunction(void *argument)
{
    (void)argument;
    uint32_t      tick = osKernelGetTickCount();
    PressureMsg_t msg = {0};
    MS5837_Data_t sample;

    for (;;)
    {
        if (!MS5837_Init())
        {
            App_RovResetStatus(PressureInit);
            osDelay(500U);
            continue;
        }
        tick = osKernelGetTickCount();
        unsigned failed = 0U;
        while (failed < 5U)
        {
            MS5837_Result_t result = MS5837_Poll(&sample);
            if (result == MS5837_DEPTH_READY)
            {
                failed = 0U;
                msg.depth = sample.depth_m;
                msg.temp = sample.temp;
                msg.connect_sta = 1U;
                /* 保证 MoveTask 看到的压力值和采样时间戳来自同一拍。 */
                taskENTER_CRITICAL();
                (void)xQueueOverwrite(PressureMessageQueueHandle, &msg);
                g_rov_health.pressure = osKernelGetTickCount();
                taskEXIT_CRITICAL();
                App_RovSetStatus(PressureInit);
            }
            else
            {
                failed = result == MS5837_IO_ERROR ? failed + 1U : 0U;
                App_RovResetStatus(PressureInit);
                msg = (PressureMsg_t){0};
                (void)xQueueOverwrite(PressureMessageQueueHandle, &msg);
            }
            App_WaitNext(&tick, PERIOD_PRESSURE_MS);
        }
        osDelay(500U);
    }
}
