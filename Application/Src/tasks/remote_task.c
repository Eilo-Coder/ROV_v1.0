/**
  * @file    remote_task.c
  * @brief   SBUS 遥控输入：调 Remote_Data_Check() 解析，合法帧投 SbusMessageQueue
  * @note    入口函数 RemoteTaskFunction 由 CubeMX 在 MX_FREERTOS_Init() 中以 osThreadNew 创建，
  *          函数名必须与 .ioc 的 Entry Function 逐字一致（As external 约定）。
  *          队列由 CubeMX 统一创建，本任务只使用句柄，严禁再次 osMessageQueueNew。
  *          本任务不含协议逻辑：解析在 Components/Device/Remote_Control.c。
  */
#include "remote_task.h"
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "app_config.h"
#include "app_queues.h"
#include "app_types.h"
#include "app_rov.h"
#include "Remote_Control.h"
#include <string.h>
#include <stddef.h>

/* 队列是 1 深的"邮箱"：生产者 xQueueOverwrite，消费者 xQueuePeek */

/* 编译期锁定：memcpy 的 16 通道区域必须正好填满 SbusMsg_t 的 CH1~CH16 */
_Static_assert(sizeof(((Remote_Control_Typedef *)0)->CH) == 32, "CH[16] 必须 32 字节");
_Static_assert(offsetof(SbusMsg_t, Connect) == 32, "SbusMsg_t.CH1~CH16 必须占 32 字节");

/** 把设备层解析结果转成队列消息并发布（只留最新一帧） */
static void Remote_Publish(void)
{
    SbusMsg_t msg;

    /* CH1~CH16 是 16 个 int16，与 remote_control.CH[16] 内存布局一致，直接拷 */
    memcpy(&msg.CH1, remote_control.CH, sizeof(remote_control.CH));
    msg.Connect = remote_control.ConnectState;

    (void)xQueueOverwrite(SbusMessageQueueHandle, &msg);
}

void RemoteTaskFunction(void *argument)
{
    (void)argument;
    uint32_t tick = osKernelGetTickCount();

    for (;;)
    {
        /* ⚠️ 必须无条件发布，不能写成 if (Remote_Data_Check()) { Remote_Publish(); }
           SBUS_TrackLink 每次调用都会更新 ConnectState，失联后它会变成 0；
           但如果只在收到帧时才发布，这个 0 永远刷不进队列，ControlTask_Function 会一直
           看到旧的 Connect=1 —— SBUS 就永久霸占控制源，拔掉遥控器后上位机再也
           抢不回控制权。host_task 的 Host_Publish 也是同样的无条件发布写法。 */
        (void)Remote_Data_Check();
        Remote_Publish();

        tick += PERIOD_REMOTE_MS;
        osDelayUntil(tick);
    }
}
