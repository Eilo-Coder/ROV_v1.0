/**
  * @file    ano_send_task.c
  * @brief   ANO 地面站遥测发送 —— 从状态队列取快照，组帧后经共用 USART6 发出
  * @note    分层：协议组帧在 Components/Device/AnoDT.c；本任务只负责取数据、
  *            投 netAnoTxQueue 并通过 MiniPC_SendRaw 发出。
  *            按 100 ms 周期发送姿态帧和深度帧各一帧，满足地面站显示需求，
  *            同时避免高频组帧拖累控制链。
  */
#include "ano_send_task.h"
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "app_config.h"
#include "app_queues.h"
#include "app_types.h"
#include "app_rov.h"
#include "MiniPC.h"
#include "AnoDT.h"
#include <string.h>

#define ANO_SEND_PERIOD_MS      100U  /**< 遥测发送周期（ms） */
#define ANO_TX_ITEM_SIZE        130U  /**< 发送队列单项字节数 */

/** 待发送的一包：与 netAnoTxQueueHandle 的 Item Size 130 对齐。 */
typedef struct
{
    uint8_t  data[ANO_TX_ITEM_SIZE];
    uint16_t len;  /**< 帧字节数 */
} AnoTxPacket_t;

void AnoSendTaskFunction(void *argument)
{
    (void)argument;
    uint32_t      tick = osKernelGetTickCount();
    RovStatus_t   status = {0};
    AnoTxPacket_t pkt;
    uint16_t      n;  /**< 组帧写入长度 */

    for (;;)
    {
        /* 取最新状态快照（1 深邮箱，peek 即可） */
        if (xQueuePeek(RovStatusQueueHandle, &status, 0) != pdTRUE)
        {
            tick += ANO_SEND_PERIOD_MS;
            osDelayUntil(tick);
            continue;
        }

        /* ---- 姿态帧 0x03（度，地面站按 ×100 解析）---- */
        memset(&pkt, 0, sizeof(pkt));
        n = AnoDT_BuildAttitude(status.AngleRoll, status.AnglePitch, status.AngleYaw,
                                0U, pkt.data, (uint16_t)sizeof(pkt.data));
        if ((n > 0U) && (n <= ANO_TX_ITEM_SIZE))
        {
            pkt.len = n;
            (void)xQueueOverwrite(netAnoTxQueueHandle, &pkt);
            (void)MiniPC_SendRaw(pkt.data, pkt.len);
        }

        /* ---- 深度帧 0x05（cm）---- */
        memset(&pkt, 0, sizeof(pkt));
        n = AnoDT_BuildHeight((int32_t)(status.MS5837Depth * 100.0f),
                              0U, pkt.data, (uint16_t)sizeof(pkt.data));
        if ((n > 0U) && (n <= ANO_TX_ITEM_SIZE))
        {
            pkt.len = n;
            (void)xQueueOverwrite(netAnoTxQueueHandle, &pkt);
            (void)MiniPC_SendRaw(pkt.data, pkt.len);
        }

        tick += ANO_SEND_PERIOD_MS;
        osDelayUntil(tick);
    }
}
