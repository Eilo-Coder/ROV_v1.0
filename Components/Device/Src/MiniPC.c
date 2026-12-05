/**
  ******************************************************************************
  * @file    MiniPC.c
  * @brief   水下鲁班猫（MiniPC / 上位机）通信协议实现（协议说明见 MiniPC.h）
  * @details 文件结构（从上到下，改哪块就看哪块）：
  *            [1] 帧内偏移        —— 协议里每个字节的位置
  *            [2] 内部状态
 *            [3] 纯函数          —— 校验 / 合成 / 解包 / 数据处理 / 遥测编码，不碰硬件，可在 PC 上单测
 *            [4] 接收接口        —— UART_Init / Data_Check / GetCtrl
 *            [5] 发送接口        —— BindTransport / SendAck / BuildAck / MotionBits / 编解码
 *            [6] 统计
  *            [7] 可选流式解析    —— MINIPC_USE_STREAM_PARSER = 1 时才编译
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "MiniPC.h"
#include "bsp_uart.h"
#include <stddef.h>
#include <string.h>

/* [1] 帧内偏移 -------------------------------------------------------------- */

#define MINIPC_PORT            BSP_UART_6   /* 鲁班猫接在 USART6 PC6/PC7 */

#define OFF_HEAD0        0U   /* 0x7F */
#define OFF_HEAD1        1U   /* 0xF7 */
#define OFF_ADDR         2U   /* 0x01 */
#define OFF_FUNC         3U   /* 0xC1 / 0xD1 */
#define OFF_LEN          4U   /* 数据区长度 */
#define OFF_PAYLOAD      5U   /* 数据区起点 */
#define OFF_CKSUM        (OFF_PAYLOAD + MINIPC_CTRL_PAYLOAD)   /* 16：累加校验 */

#define AXIS_COUNT       4U   /* forward / strafe / yawrate / vertical */

/* [2] 内部状态 -------------------------------------------------------------- */

uint8_t MiniPC_Rx_Buf[MINIPC_RX_BUF_NUM];   /**< DMA 直接写入，判断/解包都从这里拿 */

static MiniPC_Ctrl_t   s_ctrl;        /**< 最近一帧（已滤波/死区） */
static MiniPC_Stats_t   s_stats;       /**< 收发统计 */
static int32_t          s_lpf[AXIS_COUNT]; /**< 低通状态，Q8 定点 */
static uint16_t         s_lost_checks; /**< 连续多少次 Data_Check 没拿到合法帧 */
static MiniPC_SendFn    s_send;        /**< 物理发送通道，UART_Init 里绑定 */

static uint8_t MiniPC_UartSend(const uint8_t *buf, uint16_t len);  /* 实现在 [5] */

#if (MINIPC_USE_STREAM_PARSER != 0)
typedef enum { ST_HEAD0 = 0, ST_HEAD1, ST_ADDR, ST_FUNC, ST_LEN, ST_DATA, ST_CKSUM } ParserState_e;
static ParserState_e s_state;
static uint8_t s_payload[MINIPC_CTRL_PAYLOAD];
static uint8_t s_len;
static uint8_t s_idx;
#endif

/* [3] 纯函数：校验 / 合成 / 解包 / 数据处理 --------------------------------- */

/**
 * @brief  累加校验（低 8 位）。
 * @note   MINIPC_CKSUM_INCLUDE_HEADER = 0：只加数据区（协议示例 0x42 的算法，默认）；
 *         = 1：帧头~长度一起加（协议正文的说法）。
 */
static uint8_t MiniPC_CalcChecksum(uint8_t func, uint8_t len, const uint8_t *payload)
{
    uint32_t sum = 0U;
    uint8_t i;

#if (MINIPC_CKSUM_INCLUDE_HEADER != 0)
    sum += MINIPC_HEAD0 + MINIPC_HEAD1 + MINIPC_ADDR + func + len;
#else
    (void)func;
    (void)len;
#endif
    for (i = 0U; i < len; i++)
    {
        sum += payload[i];
    }
    return (uint8_t)(sum & 0xFFU);
}

/**
  * @brief  判断一整帧是否合法：长度 17 + 帧头 + 地址 + 功能码 + 数据长度 + 校验和。
  * @note   协议没有固定帧尾，最后一字节是累加校验，所以"判帧尾"就是"比对校验和"。
  */
static bool MiniPC_FrameIsValid(const uint8_t *buf, uint16_t len)
{
    if (len != MINIPC_CTRL_FRAME) { return false; }
    if ((buf[OFF_HEAD0] != MINIPC_HEAD0) || (buf[OFF_HEAD1] != MINIPC_HEAD1)) { return false; }
    if ((buf[OFF_ADDR] != MINIPC_ADDR) || (buf[OFF_FUNC] != MINIPC_FUNC_CTRL)) { return false; }
    if (buf[OFF_LEN] != MINIPC_CTRL_PAYLOAD) { return false; }

    return (buf[OFF_CKSUM] == MiniPC_CalcChecksum(MINIPC_FUNC_CTRL, MINIPC_CTRL_PAYLOAD, &buf[OFF_PAYLOAD]));
}

/**
  * @brief  成对字节合成有符号量：正=pos 字节，负=neg 字节。
  * @note   协议规定前进/后退互斥（一方非零另一方为 0），直接相减即可；
  *         用 int32 中间量避免 255*1000 溢出 int16。
  */
static int16_t MiniPC_MixSigned(uint8_t pos, uint8_t neg)
{
    int32_t d = (((int32_t)pos - (int32_t)neg) * 1000) / 255;

    if (d >  1000) { d =  1000; }
    if (d < -1000) { d = -1000; }
    return (int16_t)d;
}

/**
  * @brief  一阶低通：y += a*(x-y)，Q8 定点实现，不引入浮点。
  * @param  state 滤波器状态（Q8），由调用方保存、初值 0
  * @param  x     本帧输入
  * @retval 滤波后的输出
  * @note   MINIPC_LPF_ALPHA_Q8 = 256 时直通不滤波。
  */
static int16_t MiniPC_Lpf(int32_t *state, int16_t x)
{
#if (MINIPC_LPF_ALPHA_Q8 >= 256U)
    return x;
#else
    *state += ((((int32_t)x << 8) - *state) * (int32_t)MINIPC_LPF_ALPHA_Q8) >> 8;
    return (int16_t)((*state + 128) >> 8);
#endif
}

/** 死区：绝对值小于 MINIPC_DEADBAND 的量当作 0，消手抖。 */
static int16_t MiniPC_Deadzone(int16_t v)
{
    if ((v > -(int16_t)MINIPC_DEADBAND) && (v < (int16_t)MINIPC_DEADBAND)) { return 0; }
    return v;
}

/** 对一个轴做"滤波 -> 死区"（映射在 MixSigned 里已经完成）。 */
static void MiniPC_ProcessAxis(int16_t *axis, int32_t *lpf_state)
{
    *axis = MiniPC_Deadzone(MiniPC_Lpf(lpf_state, *axis));
}

/**
  * @brief  11 字节原始载荷 -> 结构化字段（先 memcpy 原始字节，再合成有符号量，再数据处理）。
  */
static void MiniPC_Decode(const uint8_t *p, MiniPC_Ctrl_t *out)
{
    memcpy(out->raw, p, MINIPC_CTRL_PAYLOAD);

    /* 映射：成对字节 -> ±1000 */
    out->forward = MiniPC_MixSigned(p[0], p[1]);   /* B1 前进 / B2 后退        */
    out->strafe  = MiniPC_MixSigned(p[3], p[2]);   /* B3 左平移 / B4 右平移，正方向为右 */
    out->yawrate = MiniPC_MixSigned(p[5], p[4]);   /* B5 左转 / B6 右转，正方向为右转   */
    out->vertical = MiniPC_MixSigned(p[6], p[7]);  /* B7 上升 / B8 下降，正方向为上升   */

    /* 数据处理：先滤波，后死区 */
    MiniPC_ProcessAxis(&out->forward,  &s_lpf[0]);
    MiniPC_ProcessAxis(&out->strafe,   &s_lpf[1]);
    MiniPC_ProcessAxis(&out->yawrate,  &s_lpf[2]);
    MiniPC_ProcessAxis(&out->vertical, &s_lpf[3]);

    /* 开关量不滤波，原样取位 */
    out->depth_hold = ((p[8] & MINIPC_STAT_DEPTH_HOLD) != 0U) ? 1U : 0U;
    out->stabilize  = ((p[8] & MINIPC_STAT_STABILIZE)  != 0U) ? 1U : 0U;
    out->light       = p[9];
    out->reserved    = p[10];
}

/**
  * @brief  链路状态跟踪：拿到合法帧就清计数，否则累加；超过阈值判失联。
  * @note   设备层拿不到系统 tick，所以用"被调用了多少次"计时，调用方必须周期调用。
  */
static void MiniPC_TrackLink(bool frame_ok, MiniPC_Ctrl_t *out)
{
    if (frame_ok)
    {
        s_lost_checks = 0U;
    }
    else if (s_lost_checks < MINIPC_LINK_LOST_CHECKS)
    {
        s_lost_checks++;
    }
    out->linked = (s_lost_checks < MINIPC_LINK_LOST_CHECKS) ? 1U : 0U;
}

/** 复位滤波/链路/统计状态（上电或重连时）。 */
static void MiniPC_ResetState(void)
{
    memset(&s_ctrl,  0, sizeof(s_ctrl));
    memset(&s_stats, 0, sizeof(s_stats));
    memset(s_lpf,    0, sizeof(s_lpf));
    s_lost_checks = MINIPC_LINK_LOST_CHECKS;   /* 开机先当失联，收到第一帧才算连上 */
}

/* [4] 接收接口 -------------------------------------------------------------- */

void MiniPC_UART_Init(void)
{
    MiniPC_ResetState();
    (void)MiniPC_BindTransport(MiniPC_UartSend);   /* 默认发送通道 = USART6 */
    BSP_UART_RegisterRx(MINIPC_PORT, MiniPC_Rx_Buf, MINIPC_RX_BUF_NUM);
}

bool MiniPC_Data_Check(void)
{
    uint16_t len = 0U;
    bool frame_ok = false;

    if (BSP_UART_TakeFrame(MINIPC_PORT, &len))
    {
        if (MiniPC_FrameIsValid(MiniPC_Rx_Buf, len))
        {
            MiniPC_Decode(&MiniPC_Rx_Buf[OFF_PAYLOAD], &s_ctrl);
            s_stats.frames_ok++;
            frame_ok = true;
        }
        else if (len != MINIPC_CTRL_FRAME) { s_stats.err_len++;   }
        else                               { s_stats.err_cksum++; }
    }

    MiniPC_TrackLink(frame_ok, &s_ctrl);   /* 没帧也要调，否则永远判不了失联 */
    return frame_ok;
}

const MiniPC_Ctrl_t *MiniPC_GetCtrl(void)
{
    return &s_ctrl;
}

/* [5] 发送接口 -------------------------------------------------------------- */

bool MiniPC_BindTransport(MiniPC_SendFn send_fn)
{
    if (send_fn == NULL) { return false; }
    s_send = send_fn;
    return true;
}

/** 串口通道发送函数：交给 BSP 中断发送，忙时返回 0。 */
static uint8_t MiniPC_UartSend(const uint8_t *buf, uint16_t len)
{
    return BSP_UART_Send(MINIPC_PORT, buf, len);
}

/* ---- 应答帧 B1：运动状态位 ---- */

uint8_t MiniPC_MotionBits(const MiniPC_Ctrl_t *ctrl)
{
    uint8_t bits = 0U;

    if ((ctrl == NULL) || (ctrl->linked == 0U)) { return 0U; }   /* 失联 = 没在动 */

    if (ctrl->forward  > 0)    { bits |= MINIPC_MOTION_FRONT; }
    if (ctrl->forward  < 0)    { bits |= MINIPC_MOTION_BACK;  }
    if (ctrl->strafe   < 0)    { bits |= MINIPC_MOTION_LEFT;  }   /* strafe 正方向 = 右 */
    if (ctrl->strafe   > 0)    { bits |= MINIPC_MOTION_RIGHT; }
    if (ctrl->yawrate  < 0)    { bits |= MINIPC_MOTION_LTURN; }   /* yawrate 正方向 = 右转 */
    if (ctrl->yawrate  > 0)    { bits |= MINIPC_MOTION_RTURN; }
    if (ctrl->vertical > 0)    { bits |= MINIPC_MOTION_UP;    }   /* vertical 正方向 = 上升 */
    if (ctrl->vertical < 0)    { bits |= MINIPC_MOTION_DOWN;  }
    return bits;
}

/* ---- 应答帧 B2~B7：物理量 -> uint16（公式见 MiniPC.h 编码契约表） ---- */

/**
 * @brief  通用缩放：raw = (value + offset) * scale，四舍五入后钳到 0~65535。
 * @note   NaN 和负数都归 0，所以传感器没初始化（全 0）时发出去的是 0 而不是乱码。
 */
static uint16_t MiniPC_ScaleToU16(float value, float offset, float scale)
{
    float scaled = (value + offset) * scale;

    if (!(scaled > 0.0f))   { return 0U; }       /* 负数 / NaN */
    if (scaled >= 65535.0f) { return 0xFFFFU; }   /* 超量程 */
    return (uint16_t)(scaled + 0.5f);
}

/** 通用反缩放：value = raw / scale - offset。 */
static float MiniPC_UnscaleFromU16(uint16_t raw, float offset, float scale)
{
    return (((float)raw / scale) - offset);
}

uint16_t MiniPC_EncodeAngle(float deg)     { return MiniPC_ScaleToU16(deg,     MINIPC_ANGLE_OFFSET_DEG, MINIPC_ANGLE_SCALE); }
uint16_t MiniPC_EncodeDepth(float depth_m) { return MiniPC_ScaleToU16(depth_m, MINIPC_DEPTH_OFFSET_M,  MINIPC_DEPTH_SCALE); }
uint16_t MiniPC_EncodeTemp(float temp_c)   { return MiniPC_ScaleToU16(temp_c,  MINIPC_TEMP_OFFSET_C,   MINIPC_TEMP_SCALE);  }

float MiniPC_DecodeAngle(uint16_t raw) { return MiniPC_UnscaleFromU16(raw, MINIPC_ANGLE_OFFSET_DEG, MINIPC_ANGLE_SCALE); }
float MiniPC_DecodeDepth(uint16_t raw) { return MiniPC_UnscaleFromU16(raw, MINIPC_DEPTH_OFFSET_M,  MINIPC_DEPTH_SCALE); }
float MiniPC_DecodeTemp(uint16_t raw)  { return MiniPC_UnscaleFromU16(raw, MINIPC_TEMP_OFFSET_C,   MINIPC_TEMP_SCALE);  }

/** 按 MINIPC_ATTITUDE_SELECT 决定姿态角槽位发哪个角（默认 Yaw）。 */
static float MiniPC_PickAttitude(const MiniPC_Telemetry_t *tel)
{
#if (MINIPC_ATTITUDE_SELECT == 1)
    return tel->roll_deg;
#elif (MINIPC_ATTITUDE_SELECT == 2)
    return tel->pitch_deg;
#else
    return tel->yaw_deg;
#endif
}

uint16_t MiniPC_BuildAck(const MiniPC_Telemetry_t *tel, uint8_t *buf, uint16_t cap)
{
    uint16_t attitude;
    uint16_t depth;
    uint16_t temp;

    if ((tel == NULL) || (buf == NULL) || (cap < MINIPC_ACK_FRAME)) { return 0U; }

    attitude = MiniPC_EncodeAngle(MiniPC_PickAttitude(tel));
    depth    = MiniPC_EncodeDepth(tel->depth_m);
    temp     = MiniPC_EncodeTemp(tel->temp_c);

    buf[0]  = (uint8_t)MINIPC_HEAD0;
    buf[1]  = (uint8_t)MINIPC_HEAD1;
    buf[2]  = (uint8_t)MINIPC_ADDR;
    buf[3]  = (uint8_t)MINIPC_FUNC_ACK;
    buf[4]  = (uint8_t)MINIPC_ACK_PAYLOAD;
    buf[5]  = tel->motion;                                 /* B1     运动状态位           */
    buf[6]  = (uint8_t)((attitude >> 8) & 0xFFU);          /* B2~B3  Data1 姿态角，大端    */
    buf[7]  = (uint8_t)( attitude        & 0xFFU);
    buf[8]  = (uint8_t)((depth    >> 8) & 0xFFU);          /* B4~B5  Data2 深度，大端      */
    buf[9]  = (uint8_t)( depth             & 0xFFU);
    buf[10] = (uint8_t)((temp     >> 8) & 0xFFU);          /* B6~B7  Data3 温度，大端      */
    buf[11] = (uint8_t)( temp              & 0xFFU);
    buf[12] = MiniPC_CalcChecksum(MINIPC_FUNC_ACK, MINIPC_ACK_PAYLOAD, &buf[5]);

    return MINIPC_ACK_FRAME;
}

bool MiniPC_SendAck(const MiniPC_Telemetry_t *tel)
{
    uint8_t frame[MINIPC_ACK_FRAME];
    uint16_t n;

    if ((tel == NULL) || (s_send == NULL)) { return false; }   /* 参数错 / 通道未绑定 */

    n = MiniPC_BuildAck(tel, frame, (uint16_t)sizeof(frame));
    if (n == 0U) { return false; }

    if (s_send(frame, n) != 1U)
    {
        s_stats.tx_busy++;
        return false;
    }
    s_stats.tx_ok++;
    return true;
}

/* [6] 统计 ------------------------------------------------------------------ */

const MiniPC_Stats_t *MiniPC_GetStats(void)  { return &s_stats; }
void MiniPC_ResetStats(void)                { memset(&s_stats, 0, sizeof(s_stats)); }

/* [7] 可选：流式逐字节解析（CDC / USB 等无 IDLE 中断的通道用） ---------------- */

#if (MINIPC_USE_STREAM_PARSER != 0)

void MiniPC_ResetParser(void)
{
    s_state = ST_HEAD0;
    s_idx = 0U;
    s_len = 0U;
}

MiniPC_RxResult_e MiniPC_FeedByte(uint8_t byte, MiniPC_Ctrl_t *out)
{
    switch (s_state)
    {
    case ST_HEAD0:
        if (byte == MINIPC_HEAD0) { s_state = ST_HEAD1; }
        return MINIPC_RX_WAIT;

    case ST_HEAD1:
        if (byte == MINIPC_HEAD1) { s_state = ST_ADDR; }
        else if (byte != MINIPC_HEAD0) { MiniPC_ResetParser(); }  /* 连续多个 0x7F：停在 HEAD1 等真正的 0xF7 */
        return MINIPC_RX_WAIT;

    case ST_ADDR:
        if (byte != MINIPC_ADDR) { MiniPC_ResetParser(); return MINIPC_RX_ERR_ADDR; }
        s_state = ST_FUNC;
        return MINIPC_RX_WAIT;

    case ST_FUNC:
        if (byte != MINIPC_FUNC_CTRL) { MiniPC_ResetParser(); return MINIPC_RX_ERR_FUNC; }
        s_state = ST_LEN;
        return MINIPC_RX_WAIT;

    case ST_LEN:
        if (byte != MINIPC_CTRL_PAYLOAD) { MiniPC_ResetParser(); return MINIPC_RX_ERR_LEN; }
        s_len = byte;
        s_idx = 0U;
        s_state = ST_DATA;
        return MINIPC_RX_WAIT;

    case ST_DATA:
        s_payload[s_idx++] = byte;
        if (s_idx >= s_len) { s_state = ST_CKSUM; }
        return MINIPC_RX_WAIT;

    case ST_CKSUM:
    {
        uint8_t expect = MiniPC_CalcChecksum(MINIPC_FUNC_CTRL, s_len, s_payload);
        bool ok = (byte == expect);

        MiniPC_ResetParser();
        if (!ok) { return MINIPC_RX_ERR_CKSUM; }

        if (out != NULL) { MiniPC_Decode(s_payload, out); }
        s_stats.frames_ok++;
        return MINIPC_RX_FRAME;
    }

    default:
        MiniPC_ResetParser();
        return MINIPC_RX_WAIT;
    }
}

#endif /* MINIPC_USE_STREAM_PARSER */
