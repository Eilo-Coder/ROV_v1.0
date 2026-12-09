/**
  * @file    pressure_task.c
  * @brief   MS5837 深度与水温采集
  * @note    入口函数 PressureTaskFunction 由 CubeMX 在 MX_FREERTOS_Init() 中以 osThreadNew 创建，
  *          函数名必须与 .ioc 的 Entry Function 逐字一致（As external 约定）。
  *          队列由 CubeMX 统一创建，本任务只使用句柄，严禁再次 osMessageQueueNew。
  *
  *          与旧工程一致的三件事：
  *            1. 初始化传感器成功后置位 PressureInit（move_task 的定深保护读这一位）
  *            2. 每 20 ms 读一次深度/温度，覆盖写进 1 深邮箱队列
  *            3. 读失败不发布假数据，只更新 connect_sta 并撤 PressureInit；
  *               上一次的有效深度/温度仍留在 msg 里，供遥测和状态灯使用
  */
#include "pressure_task.h"
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "queue.h"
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

    /* PROM CRC / 通信失败时不置 PressureInit：
       move_task 的 Move_Block_DepthInvalid 保护生效，定深退回开环 SpeedZ，
       不会拿未经校准的深度把推进器一直往下压。 */
    if (MS5837_Init())
    {
        App_RovSetStatus(PressureInit);
    }
    else
    {
        App_RovResetStatus(PressureInit);
    }

    for (;;)
    {
        if (MS5837_Read(&sample))
        {
            /* 深度（米）、温度（0.01℃ 整数）—— host_task / move_task 按此契约读取 */
            msg.depth       = sample.depth_m;
            msg.temp        = sample.temp;
            msg.connect_sta = 1U;
            App_RovSetStatus(PressureInit);
            (void)xQueueOverwrite(PressureMessageQueueHandle, &msg);
        }
        else
        {
            /* 本帧失败：撤状态位、标注离线，但保留上一次的深度/温度 */
            msg.connect_sta = 0U;
            App_RovResetStatus(PressureInit);
        }

        tick += PERIOD_PRESSURE_MS;
        osDelayUntil(tick);
    }
}
