/**
  * @file    ano_receive_task.c
  * @brief   ANO 地面站遥控接收 —— 从共用 USART6 的旁路钩子取解析结果，投遥控队列
  * @note    分层：协议编解码在 Components/Device/AnoDT.c；本任务只负责
  *            1) 向 MiniPC 注册旁路钩子（0xAA 帧交 ANO 解析）
  *            2) 把解析结果投递到 AnoRemoteRxQueueHandle
  *            3) 链路超时管理 —— 失联必须把 Connect 清 0，否则会永久霸占控制权
  *              （失联时必须把 0 写入队列，否则上位机无法重新接管控制权）
  */
#include "ano_receive_task.h"
#include "app_period.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "app_config.h"
#include "app_queues.h"
#include "app_types.h"
#include "app_rov.h"
#include "MiniPC.h"
#include "AnoDT.h"
#include <string.h>

#include "task.h"

_Static_assert(sizeof(AnoDtRemote_t) == sizeof(AnoRemoteMsg_t), "ANO queue layout");
static AnoDtRemote_t s_pending;
static uint32_t s_rx_tick;
static bool s_have_axes;

/**
 * @brief MiniPC 扫描器发现 0xAA 帧时调用的旁路解析钩子。
 * @return 消费的字节数（>0）；非 ANO 帧返回 0 让 MiniPC 继续逐字节扫描
 */
static uint16_t AnoRx_Hook(const uint8_t *buf, uint16_t avail)
{
    uint16_t plen;
    uint16_t frame_len;

    if ((buf == NULL) || (avail < 8U)) { return 0U; }
    if (buf[0] != ANO_FRAME_HEAD) { return 0U; }

    /* 先算整帧长度，确认字节数足够再解析 */
    plen = (uint16_t)buf[4] | ((uint16_t)buf[5] << 8);
    frame_len = (uint16_t)(8U + plen);

    /* 长度字节本身不合理（噪声）→ 当作不是本协议的帧，让扫描器跳 1 字节继续找 */
    if ((frame_len < 8U) || (frame_len > ANO_FRAME_MAX)) { return 0U; }

    /* 帧头对得上但字节还没到齐 → 必须回 MINIPC_ALT_NEED_MORE，
       让扫描器保留尾巴等下一次拼接。返回 0 会把 0xAA 帧头当噪声吃掉，这一帧就丢了。 */
    if (avail < frame_len) { return MINIPC_ALT_NEED_MORE; }

    /* 0x40 只更新轴，0xE0 只更新开关。命令不能单独解锁或给旧轴续期。 */
    uint32_t now = osKernelGetTickCount();
    taskENTER_CRITICAL();
    if (s_have_axes && now - s_rx_tick >= SOURCE_STALE_MS)
    {
        s_have_axes = false;
        memset(&s_pending, 0, sizeof(s_pending));
    }
    AnoDtRemote_t parsed = s_pending;
    taskEXIT_CRITICAL();
    if (!AnoDT_Parse(buf, frame_len, &parsed)) { return 0U; }
    taskENTER_CRITICAL();
    if (buf[3] == ANO_FRAME_ID_REMOTE)
    {
        if (!s_have_axes) { parsed.lock = 0U; }
        s_have_axes = true;
        s_rx_tick = now;
        s_pending = parsed;
    }
    else if (s_have_axes)
    {
        s_pending.lock = parsed.lock;
        s_pending.clear = parsed.clear;
    }
    taskEXIT_CRITICAL();
    return frame_len;
}

void AnoReceiveTaskFunction(void *argument)
{
    (void)argument;
    uint32_t tick = osKernelGetTickCount();
    MiniPC_SetAltHook(AnoRx_Hook);
    AnoRemoteMsg_t msg = {0};
    for (;;)
    {
        taskENTER_CRITICAL();
        if (s_have_axes && osKernelGetTickCount() - s_rx_tick >= SOURCE_STALE_MS)
        {
            s_have_axes = false;
            memset(&s_pending, 0, sizeof(s_pending));
        }
        memcpy(&msg, &s_pending, sizeof(msg));
        msg.Connect = s_have_axes;
        g_rov_health.ano = s_rx_tick;
        taskEXIT_CRITICAL();
        if (msg.Connect) { App_RovSetStatus(RemoteConnect); }
        else             { App_RovResetStatus(RemoteConnect); }
        (void)xQueueOverwrite(AnoRemoteRxQueueHandle, &msg);
        App_WaitNext(&tick, PERIOD_ANO_MS);
    }
}
