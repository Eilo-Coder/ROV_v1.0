/**
  * @file    control_task.c
  * @brief   输入汇聚与模式仲裁（全系统主干枢纽）
  * @note    入口函数 Control_Task 由 CubeMX 在 MX_FREERTOS_Init() 中以 osThreadNew 创建，
  *          函数名必须与 .ioc 的 Entry Function 逐字一致（As external 约定）。
  *          队列由 CubeMX 统一创建，本任务只使用句柄，严禁再次 osMessageQueueNew。
  */
#include "control_task.h"
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "app_config.h"
#include "app_queues.h"
#include "app_types.h"
#include "app_rov.h"

void Control_Task(void *argument)
{
    (void)argument;
    uint32_t tick = osKernelGetTickCount();
    RovControl_t ctrl = {0};
    SbusMsg_t    sbus = {0};
    HostReceiveMsg_t host = {0};
    AnoRemoteMsg_t   ano  = {0};
    RadarMsg_t   radar = {0};

    for (;;)
    {

        /* TODO: 依次 peek 各路输入（任一路无数据都要能继续运行） */
        (void)xQueuePeek(SbusMessageQueueHandle, &sbus, 0);
        (void)xQueuePeek(HostMessageQueueHandle, &host, 0);
        (void)xQueuePeek(AnoRemoteRxQueueHandle, &ano, 0);
#if APP_USE_RADAR
        (void)xQueuePeek(RadarMessageQueueHandle, &radar, 0);
#endif

        /* TODO: 按 APP_USE_* / HostEn 选择控制源 */
        (void)radar;
        /* TODO: Mode 位仲裁（RovStart / YawControl / DeepinControl / PitchRollControl） */
        /* TODO: PositionZ 累加后必须钳位到 [DEPTH_MIN_TARGET, DEPTH_MAX_TARGET] */
        /* TODO: 速度按 CMD_SPEED_LIMIT 限幅 */
        ctrl.Mode |= 0U;
        (void)xQueueOverwrite(RovControlQueueHandle, &ctrl);
        tick += PERIOD_CONTROL_MS;
        osDelayUntil(tick);
    }
}
