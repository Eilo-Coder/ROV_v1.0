/* 每 100 ms 组装两帧，由 HostTask 统一调度 USART6 发送。 */
#include "ano_send_task.h"
#include "app_period.h"
#include "app_queues.h"
#include "app_types.h"
#include "queue.h"
#include "AnoDT.h"

volatile uint32_t g_dbg_ano_tx_dropped;

void AnoSendTaskFunction(void *argument)
{
    (void)argument;
    uint32_t tick = osKernelGetTickCount();
    RovStatus_t status;
    AnoTxPacket_t pkt = {0};
    for (;;)
    {
        if (xQueuePeek(RovStatusQueueHandle, &status, 0) == pdTRUE)
        {
            uint16_t a = AnoDT_BuildAttitude(status.AngleRoll, status.AnglePitch,
                                              status.AngleYaw, 0U, pkt.data, sizeof(pkt.data));
            uint16_t b = AnoDT_BuildHeight((int32_t)(status.MS5837Depth * 100.0f),
                                           0U, pkt.data + a, sizeof(pkt.data) - a);
            pkt.len = a + b;
            if (!a || !b || xQueueSend(netAnoTxQueueHandle, &pkt, 0) != pdPASS)
            {
                g_dbg_ano_tx_dropped++;
            }
        }
        App_WaitNext(&tick, 100U);
    }
}
