/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : Remote_Control.c
  * @brief          : SBUS 遥控器协议解析（USART3，100000 9N1）
  * @attention      : SBUS_Rx_Buf 是任务侧读缓冲，BSP_UART_Read() 把环形缓冲里的字节拷进来
  ******************************************************************************
  * @details        文件结构（和 MiniPC.c 保持同一套路，改哪块就看哪块）：
  *            [1] 配置            —— 帧长 / 帧头帧尾 / 端口
  *            [2] 内部状态
  *            [3] 纯函数          —— 判断 / 解码 / 链路跟踪，不碰硬件
  *            [4] 接收接口        —— UART_Init / Data_Check
  *            [5] 拨杆三态与回调  —— 给应用层用的便利功能
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "Remote_Control.h"
#include "cmsis_os2.h"
#include "app_config.h"
#include "bsp_uart.h"
#include "stddef.h"
#include <stdint.h>
#include <string.h>

/* [1] 配置 ------------------------------------------------------------------ */

#define SBUS_FRAME_LEN   25U          /* 一帧 25 字节 */
#define SBUS_HEAD_BYTE   0x0FU        /* 帧头          */
#define SBUS_TAIL_BYTE   0x00U        /* 帧尾          */
#define SBUS_FLAG_IDX    23U          /* 标志字节位置（帧尾前一个） */
#define SBUS_PORT        BSP_UART_3   /* 遥控接收机接在 USART3 PD8/PD9 */

/* [2] 内部状态 -------------------------------------------------------------- */

/** @brief 任务侧读缓冲：BSP_UART_Read() 每次最多取 SBUS_RX_BUF_NUM 字节 */
uint8_t SBUS_Rx_Buf[SBUS_RX_BUF_NUM];

/**
 * @brief 接收累积区：跨 Data_Check 调用存活。
 * @note  SBUS 是连续流，IDLE 不保证落在帧边界（可能收到半帧，也可能两帧粘一起），
 *        所以必须自己拼接，再从里面按 0x0F 帧头 + 0x00 帧尾扫出完整帧。
 */
static uint8_t  s_acc[SBUS_RX_ACC_NUM];
static uint16_t s_acc_len;

/** @brief 遥控器通道数据全局实例 */
Remote_Control_Typedef remote_control;

/** @brief 连续多少次 Data_Check 没拿到"合法且未失控"的帧 */
static uint32_t s_last_good;

/**
 * @brief 各通道拨杆状态变化回调池
 * @note  由应用层通过 SBUS_Channel_Register 注册，设备层只负责在状态变化时触发
 */
static SBUS_ChannelCallback channel_callbacks[16];

/* [3] 纯函数：判断 / 解码 / 链路跟踪 ------------------------------------------ */

/**
 * @brief  判断一帧 SBUS 是否合法：长度 25 + 帧头 0x0F + 帧尾 0x00
 * @param  buf  接收缓冲
 * @param  len  本帧实际字节数（半包时帧尾位置是上一帧残留，所以必须先验长度）
 * @retval true = 合法
 */
static bool SBUS_FrameIsValid(const uint8_t *buf, uint16_t len)
{
    return (len == SBUS_FRAME_LEN)
        && (buf[0]  == SBUS_HEAD_BYTE)
        && (buf[SBUS_FRAME_LEN - 1U] == SBUS_TAIL_BYTE);
}

/* 失控标志立即撤销控制权，静默按系统 tick 判断。 */
static void SBUS_TrackLink(bool frame_ok)
{
    uint32_t now = osKernelGetTickCount();
    if (frame_ok)
    {
        s_last_good = now;
        remote_control.ConnectState = 1U;
    }
    else if (remote_control.Failsafe || remote_control.FrameLost || now - s_last_good >= SOURCE_STALE_MS)
    {
        remote_control.ConnectState = 0U;
    }
}

void SBUS_TO_RC(const uint8_t *sbus_buf, Remote_Control_Typedef *remote_ctrl)
{
    remote_ctrl->CH1  = ((int16_t)sbus_buf[ 1] >> 0 | ((int16_t)sbus_buf[ 2] << 8 )) & 0x07FF;
    remote_ctrl->CH2  = ((int16_t)sbus_buf[ 2] >> 3 | ((int16_t)sbus_buf[ 3] << 5 )) & 0x07FF;
    remote_ctrl->CH3  = ((int16_t)sbus_buf[ 3] >> 6 | ((int16_t)sbus_buf[ 4] << 2 ) | (int16_t)sbus_buf[ 5] << 10 ) & 0x07FF;
    remote_ctrl->CH4  = ((int16_t)sbus_buf[ 5] >> 1 | ((int16_t)sbus_buf[ 6] << 7 )) & 0x07FF;
    remote_ctrl->CH5  = ((int16_t)sbus_buf[ 6] >> 4 | ((int16_t)sbus_buf[ 7] << 4 )) & 0x07FF;
    remote_ctrl->CH6  = ((int16_t)sbus_buf[ 7] >> 7 | ((int16_t)sbus_buf[ 8] << 1 ) | (int16_t)sbus_buf[ 9] << 9 ) & 0x07FF;
    remote_ctrl->CH7  = ((int16_t)sbus_buf[ 9] >> 2 | ((int16_t)sbus_buf[10] << 6 )) & 0x07FF;
    remote_ctrl->CH8  = ((int16_t)sbus_buf[10] >> 5 | ((int16_t)sbus_buf[11] << 3 )) & 0x07FF;
    remote_ctrl->CH9  = ((int16_t)sbus_buf[12] << 0 | ((int16_t)sbus_buf[13] << 8 )) & 0x07FF;
    remote_ctrl->CH10 = ((int16_t)sbus_buf[13] >> 3 | ((int16_t)sbus_buf[14] << 5 )) & 0x07FF;
    remote_ctrl->CH11 = ((int16_t)sbus_buf[14] >> 6 | ((int16_t)sbus_buf[15] << 2 ) | (int16_t)sbus_buf[16] << 10 ) & 0x07FF;
    remote_ctrl->CH12 = ((int16_t)sbus_buf[16] >> 1 | ((int16_t)sbus_buf[17] << 7 )) & 0x07FF;
    remote_ctrl->CH13 = ((int16_t)sbus_buf[17] >> 4 | ((int16_t)sbus_buf[18] << 4 )) & 0x07FF;
    remote_ctrl->CH14 = ((int16_t)sbus_buf[18] >> 7 | ((int16_t)sbus_buf[19] << 1 ) | (int16_t)sbus_buf[20] << 9 ) & 0x07FF;
    remote_ctrl->CH15 = ((int16_t)sbus_buf[20] >> 2 | ((int16_t)sbus_buf[21] << 6 )) & 0x07FF;
    remote_ctrl->CH16 = ((int16_t)sbus_buf[21] >> 5 | ((int16_t)sbus_buf[22] << 3 )) & 0x07FF;

    /* 标志位 */
    remote_ctrl->FrameLost = (sbus_buf[SBUS_FLAG_IDX] >> 2) & 0x01U;
    remote_ctrl->Failsafe  = (sbus_buf[SBUS_FLAG_IDX] >> 3) & 0x01U;

    /* 注：拨杆状态判断由应用层（ControlTask_Function）周期调用 SBUS_Channel_State_Update */
}

/* [4] 接收接口 -------------------------------------------------------------- */

void Remote_UART_Init(void)
{
    memset(&remote_control, 0, sizeof(remote_control));
    memset(channel_callbacks, 0, sizeof(channel_callbacks));
    memset(s_acc, 0, sizeof(s_acc));
    s_acc_len    = 0U;
    s_last_good = 0U;
    BSP_UART_RegisterRx(SBUS_PORT);          /* 环形缓冲由 BSP 内部持有 */
}

bool Remote_Data_Check(void)
{
    uint16_t len;
    uint16_t i = 0U;
    bool     link_ok = false;   /* 本次调用是否证明"链路正常" */

    len = BSP_UART_Read(SBUS_PORT, SBUS_Rx_Buf, (uint16_t)sizeof(SBUS_Rx_Buf));

    if (len > 0U)
    {
        /* ---- 1. 追加：累积区放不下时丢弃最旧的数据，保证最新字节一定能进 ---- */
        if (len > (uint16_t)(SBUS_RX_ACC_NUM - s_acc_len))
        {
            uint16_t room = (uint16_t)(SBUS_RX_ACC_NUM - s_acc_len);
            uint16_t drop = (uint16_t)(len - room);

            if (drop >= s_acc_len)
            {
                s_acc_len = 0U;
            }
            else
            {
                memmove(&s_acc[0], &s_acc[drop], (size_t)(s_acc_len - drop));
                s_acc_len = (uint16_t)(s_acc_len - drop);
            }
        }
        memcpy(&s_acc[s_acc_len], SBUS_Rx_Buf, (size_t)len);
        s_acc_len = (uint16_t)(s_acc_len + len);
    }

    /* ---- 2. 扫描：按 0x0F 帧头 + 0x00 帧尾找出所有完整的 25 字节帧 ----
       帧头对不上就跳 1 字节继续找；不能直接跳 25，因为真正的帧头可能就在后面 1~2 字节。 */
    while ((uint16_t)(s_acc_len - i) >= SBUS_FRAME_LEN)
    {
        if (SBUS_FrameIsValid(&s_acc[i], SBUS_FRAME_LEN))
        {
            SBUS_TO_RC(&s_acc[i], &remote_control);
            /* 帧合法但接收机进入了失控保护，同样不算链路正常 */
            link_ok = !remote_control.Failsafe && !remote_control.FrameLost;
            i = (uint16_t)(i + SBUS_FRAME_LEN);
            continue;
        }
        i++;
    }

    /* ---- 3. 没用掉的尾巴挪到开头，等下一次拼接（处理断帧）---- */
    if (i > 0U)
    {
        s_acc_len = (uint16_t)(s_acc_len - i);
        if (s_acc_len > 0U)
        {
            memmove(&s_acc[0], &s_acc[i], (size_t)s_acc_len);
        }
    }

    SBUS_TrackLink(link_ok);   /* 没帧也要调，否则永远判不了失联 */
    return link_ok;
}

/* [5] 拨杆三态与回调 --------------------------------------------------------- */

/**
 * @brief  根据通道值判断各通道拨杆三态（上/中/下），状态变化时触发回调
 * @param  remote_ctrl: 遥控器数据结构体指针
 * @note   阈值：<500 居下；800~1300 居中；>1800 居上；
 *         落在死区（500~800 / 1300~1800 / 边界值）时保持上一状态，防止临界抖动
 *         边沿触发：仅在状态变化瞬间调用一次已注册的回调
 *         CH[i] 为数组形式访问（与 CH1~CH16 共用同一块内存）
 * @note   由应用层周期调用（如 ControlTask_Function），回调在任务上下文执行
 */
void SBUS_Channel_State_Update(Remote_Control_Typedef *remote_ctrl)
{
    if (remote_ctrl == NULL || !remote_ctrl->ConnectState)
        return;

    for (uint8_t i = 0; i < 16; i++)
    {
        uint16_t value = remote_ctrl->CH[i];
        SBUS_Channel_State new_state;

        if      (value < 500)                  new_state = DOWN;
        else if (value > 800 && value < 1300)  new_state = CENTER;
        else if (value > 1800)                 new_state = UP;
        else                                   continue;   /* 死区：保持上一状态 */

        /* 边沿触发：仅在状态变化时调用已注册的回调 */
        if (new_state != remote_ctrl->State[i])
        {
            remote_ctrl->State[i] = new_state;
            if (channel_callbacks[i] != NULL)
            {
                channel_callbacks[i](new_state);
            }
        }
    }
}

/**
 * @brief  注册某通道拨杆状态变化回调
 * @param  channel: 通道索引（0~15，对应 CH1~CH16）
 * @param  callback: 状态变化回调（可为 NULL 取消注册）
 * @retval true: 注册成功 / false: 通道号越界
 */
bool SBUS_Channel_Register(uint8_t channel, SBUS_ChannelCallback callback)
{
    if (channel >= 16)
        return false;

    channel_callbacks[channel] = callback;
    return true;
}
