/**
  ******************************************************************************
  * @file    AnoDT.c
  * @brief   ANO 地面站协议编解码实现（纯函数，不碰硬件/队列）
  ******************************************************************************
  */

#include "AnoDT.h"
#include <string.h>

/* 帧内固定偏移 */
#define OFF_HEAD       0U  /**< 帧头在帧中的偏移 */
#define OFF_DEVICE     1U  /**< 设备 ID 偏移 */
#define OFF_DEST       2U  /**< 目标地址偏移 */
#define OFF_ID         3U  /**< 帧 ID 偏移 */
#define OFF_LEN_L      4U  /**< 长度低字节偏移 */
#define OFF_LEN_H      5U
#define OFF_PAYLOAD    6U  /**< 负载起始偏移 */
#define FRAME_OVERHEAD 8U   /* 6 字节头 + 2 字节校验 */

/** 小端读 int16 */
static int16_t Ano_ReadS16(const uint8_t *b)
{
    return (int16_t)(((uint16_t)b[0]) | ((uint16_t)b[1] << 8));
}

/** 小端写 int16 / int32 */
static void Ano_WriteS16(uint8_t *b, int16_t v)
{
    b[0] = (uint8_t)((uint16_t)v & 0xFFU);
    b[1] = (uint8_t)(((uint16_t)v >> 8) & 0xFFU);
}

static void Ano_WriteS32(uint8_t *b, int32_t v)
{
    uint32_t u = (uint32_t)v;
    b[0] = (uint8_t)(u & 0xFFU);
    b[1] = (uint8_t)((u >> 8) & 0xFFU);
    b[2] = (uint8_t)((u >> 16) & 0xFFU);
    b[3] = (uint8_t)((u >> 24) & 0xFFU);
}

/**
 * @brief 填帧头 + 长度，返回当前写入位置（= OFF_PAYLOAD）
 * @note  payload_len 必须 <= 255（长度字段实际只用了 16 位但地面站按此约定）
 */
static uint16_t Ano_BeginFrame(uint8_t id, uint8_t dest, uint8_t payload_len,
                               uint8_t *buf, uint16_t cap)
{
    if ((buf == NULL) || (cap < FRAME_OVERHEAD + (uint16_t)payload_len)) { return 0U; }

    buf[OFF_HEAD]   = ANO_FRAME_HEAD;
    buf[OFF_DEVICE] = ANO_DEVICE_ID;
    buf[OFF_DEST]   = dest;
    buf[OFF_ID]     = id;
    buf[OFF_LEN_L]  = payload_len;
    buf[OFF_LEN_H]  = 0U;
    return OFF_PAYLOAD;
}

/** 填双累加和，返回整帧字节数 */
static uint16_t Ano_FinishFrame(uint8_t *buf, uint16_t payload_end)
{
    uint8_t sum1 = 0U;
    uint8_t sum2 = 0U;
    uint16_t i;

    for (i = 0U; i < payload_end; i++)
    {
        sum1 = (uint8_t)(sum1 + buf[i]);
        sum2 = (uint8_t)(sum2 + sum1);
    }
    buf[payload_end]     = sum1;
    buf[payload_end + 1] = sum2;
    return (uint16_t)(payload_end + 2U);
}

/* ========================== 接收 ========================== */

bool AnoDT_Parse(const uint8_t *frame, uint16_t len, AnoDtRemote_t *out)
{
    uint16_t plen;
    uint16_t i;
    uint8_t  sum1 = 0U;
    uint8_t  sum2 = 0U;
    uint8_t  id;

    if ((frame == NULL) || (out == NULL) || (len < FRAME_OVERHEAD)) { return false; }
    if (frame[OFF_HEAD] != ANO_FRAME_HEAD) { return false; }

    /* 长度字段 = 负载字节数；len 必须正好 = 6 + 负载 + 2 */
    plen = (uint16_t)frame[OFF_LEN_L] | ((uint16_t)frame[OFF_LEN_H] << 8);
    if ((uint16_t)(FRAME_OVERHEAD + plen) != len) { return false; }
    if (len > ANO_FRAME_MAX) { return false; }

    /* 双累加和：只覆盖前 len-2 字节 */
    for (i = 0U; i < (uint16_t)(len - 2U); i++)
    {
        sum1 = (uint8_t)(sum1 + frame[i]);
        sum2 = (uint8_t)(sum2 + sum1);
    }
    if ((sum1 != frame[len - 2U]) || (sum2 != frame[len - 1U])) { return false; }

    id = frame[OFF_ID];

    if (id == ANO_FRAME_ID_REMOTE)
    {
        /* 0x40 遥控：14 个 int16，从 data[6] 开始，小端 */
        if (plen < 28U) { return false; }
        out->CH1     = Ano_ReadS16(&frame[6]);
        out->CH2     = Ano_ReadS16(&frame[8]);
        out->CH3     = Ano_ReadS16(&frame[10]);
        out->CH4     = Ano_ReadS16(&frame[12]);
        out->Servo0  = Ano_ReadS16(&frame[14]);
        out->Servo1  = Ano_ReadS16(&frame[16]);
        out->Servo2  = Ano_ReadS16(&frame[18]);
        out->Servo3  = Ano_ReadS16(&frame[20]);
        out->Led0    = Ano_ReadS16(&frame[22]);
        out->Led1    = Ano_ReadS16(&frame[24]);
        out->ROLL    = Ano_ReadS16(&frame[26]);
        out->PITCH   = Ano_ReadS16(&frame[28]);
        out->Servo4  = Ano_ReadS16(&frame[30]);
        out->Servo5  = Ano_ReadS16(&frame[32]);
        out->clear   = 0U;
        out->ConnectState = 1U;
        return true;
    }

    if (id == ANO_FRAME_ID_CMD)
    {
        /* 0xE0 命令：data[6]=CID，data[7]=子命令，data[8]=动作
           0x10/0x00/0x01 解锁，0x02 上锁，0x03 清角度 */
        if (plen < 3U) { return false; }
        if ((frame[6] == 0x10U) && (frame[7] == 0x00U))
        {
            if (frame[8] == 0x01U)      { out->lock = 1U; }
            else if (frame[8] == 0x02U) { out->lock = 0U; }
            else if (frame[8] == 0x03U) { out->clear = 1U; }
            else { return false; }
            out->ConnectState = 1U;
            return true;
        }
        return false;
    }

    /* Check 查询（0x00）等其它帧：本层不处理，交给上层按需应答 */
    return false;
}

/* ========================== 发送 ========================== */

uint16_t AnoDT_BuildAttitude(float roll_deg, float pitch_deg, float yaw_deg,
                             uint8_t state, uint8_t *buf, uint16_t cap)
{
    uint16_t n = Ano_BeginFrame(ANO_FRAME_ID_ATT, ANO_ADDR_SWJ, 7U, buf, cap);

    if (n == 0U) { return 0U; }
    Ano_WriteS16(&buf[n], (int16_t)(roll_deg  * 100.0f)); n += 2U;
    Ano_WriteS16(&buf[n], (int16_t)(pitch_deg * 100.0f)); n += 2U;
    Ano_WriteS16(&buf[n], (int16_t)(yaw_deg   * 100.0f)); n += 2U;
    buf[n++] = state;

    return Ano_FinishFrame(buf, n);
}

uint16_t AnoDT_BuildHeight(int32_t depth_cm, uint8_t state, uint8_t *buf, uint16_t cap)
{
    uint16_t n = Ano_BeginFrame(ANO_FRAME_ID_HEIGHT, ANO_ADDR_SWJ, 13U, buf, cap);

    if (n == 0U) { return 0U; }
    /* 无气压计：bar / add / fuse 都填深度，单位 cm 由上层约定 */
    Ano_WriteS32(&buf[n], depth_cm); n += 4U;
    Ano_WriteS32(&buf[n], depth_cm); n += 4U;
    Ano_WriteS32(&buf[n], depth_cm); n += 4U;
    buf[n++] = state;

    return Ano_FinishFrame(buf, n);
}

uint16_t AnoDT_BuildCheck(uint8_t dest_addr, uint16_t cid, uint8_t sum1, uint8_t sum2,
                          uint8_t *buf, uint16_t cap)
{
    uint16_t n = Ano_BeginFrame(ANO_FRAME_ID_CHECK, dest_addr, 3U, buf, cap);

    if (n == 0U) { return 0U; }
    /* Check 帧负载：CID 低字节 + 请求帧 SUM1 + SUM2，共 3 字节 */
    buf[n++] = (uint8_t)(cid & 0xFFU);
    buf[n++] = sum1;
    buf[n++] = sum2;

    return Ano_FinishFrame(buf, n);
}
