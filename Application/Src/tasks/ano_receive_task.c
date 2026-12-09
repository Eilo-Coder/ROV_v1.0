/**
  * @file    ano_receive_task.c
  * @brief   ANO 地面站遥控接收 —— 从共用 USART6 的旁路钩子取解析结果，投遥控队列
  * @note    分层：协议编解码在 Components/Device/AnoDT.c；本任务只负责
  *            1) 向 MiniPC 注册旁路钩子（0xAA 帧交 ANO 解析）
  *            2) 把解析结果投递到 AnoRemoteRxQueueHandle
  *            3) 链路超时管理 —— 失联必须把 Connect 清 0，否则会永久霸占控制权
  *              （旧工程 SBUS 踩过这个坑：失联后 0 刷不进队列，上位机再也抢不回控制权）
  */
#include "ano_receive_task.h"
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

/** ANO 遥控失联判定：超过此毫秒数没收到遥控帧就把 Connect 清 0。 */
#define ANO_LINK_TIMEOUT_MS     500U

/* 钩子（HostTaskFunction 上下文）写入，本任务读取。用序号判断新帧，避免加锁。 */
static AnoDtRemote_t s_pending;
static volatile uint16_t s_seq;
static AnoRemoteMsg_t s_published;
static uint16_t s_seen_seq;

/**
 * @brief MiniPC 扫描器发现 0xAA 帧时调用的旁路解析钩子。
 * @return 消费的字节数（>0）；非 ANO 帧返回 0 让 MiniPC 继续逐字节扫描
 */
static uint16_t AnoRx_Hook(const uint8_t *buf, uint16_t avail)
{
    AnoDtRemote_t parsed;
    uint16_t plen;
    uint16_t frame_len;

    if ((buf == NULL) || (avail < 8U)) { return 0U; }
    if (buf[0] != ANO_FRAME_HEAD) { return 0U; }

    /* 先算整帧长度，确认字节数足够再解析 */
    plen = (uint16_t)buf[4] | ((uint16_t)buf[5] << 8);
    frame_len = (uint16_t)(8U + plen);
    if ((frame_len < 8U) || (frame_len > ANO_FRAME_MAX) || (avail < frame_len)) { return 0U; }

    if (!AnoDT_Parse(buf, frame_len, &parsed)) { return 0U; }

    /* 只更新待发布缓冲 + 序号；队列投递交给本任务，保持单一写入者 */
    s_pending = parsed;
    s_seq++;
    return frame_len;
}

void AnoReceiveTaskFunction(void *argument)
{
    (void)argument;
    uint32_t tick = osKernelGetTickCount();
    uint16_t lost_ms = ANO_LINK_TIMEOUT_MS;   /* 开机先当失联 */

    /* 注册旁路钩子：让共用 USART6 上的 ANO 帧被识别出来 */
    MiniPC_SetAltHook(AnoRx_Hook);

    memset(&s_pending, 0, sizeof(s_pending));
    memset(&s_published, 0, sizeof(s_published));
    s_published.Connect = 0;
    (void)xQueueOverwrite(AnoRemoteRxQueueHandle, &s_published);

    for (;;)
    {
        if (s_seq != s_seen_seq)
        {
            /* 收到新帧：两个结构布局一一对应，用 memcpy 保证字段一致 */
            memcpy(&s_published, &s_pending, sizeof(s_published));
            s_published.Connect = 1;
            s_seen_seq = s_seq;
            lost_ms = 0U;
            App_RovSetStatus(RemoteConnect);
            (void)xQueueOverwrite(AnoRemoteRxQueueHandle, &s_published);
        }
        else if (lost_ms < ANO_LINK_TIMEOUT_MS)
        {
            lost_ms++;
            if (lost_ms >= ANO_LINK_TIMEOUT_MS)
            {
                /* 失联：必须把 Connect 清 0 刷进队列，否则会永久霸占控制权 */
                s_published.Connect = 0;
                s_published.lock = 0;
                App_RovResetStatus(RemoteConnect);
                (void)xQueueOverwrite(AnoRemoteRxQueueHandle, &s_published);
            }
        }

        tick += PERIOD_ANO_MS;
        osDelayUntil(tick);
    }
}
