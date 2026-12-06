/**
  ******************************************************************************
  * @file    MiniPC.c
  * @brief   上位机（MiniPC / 鲁班猫）通信协议实现（协议说明见 MiniPC.h）
  * @details 文件结构（从上到下，改哪块就看哪块）：
  *            [1] 帧内偏移        —— 协议里每个字节的位置
  *            [2] 内部状态
  *            [3] 纯函数          —— 校验 / 解包 / 数据处理 / 遥测编码，不碰硬件
  *            [4] 接收接口        —— UART_Init / Data_Check / GetCtrl
  *            [5] 发送接口        —— BindTransport / SendAck / MotionBits / 编码
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "MiniPC.h"
#include "bsp_uart.h"
#include <stddef.h>
#include <string.h>

/* [1] 帧内偏移 -------------------------------------------------------------- */

#define MINIPC_PORT            BSP_UART_6   /* 上位机接在 USART6 PC6/PC7 */

#define OFF_HEAD0        0U   /* 0x7F */
#define OFF_HEAD1        1U   /* 0xF7 */
#define OFF_ADDR         2U   /* 0x01 */
#define OFF_FUNC         3U   /* 0xC1 / 0xD1 */
#define OFF_LEN          4U   /* 数据区长度 */
#define OFF_PAYLOAD      5U   /* 数据区起点 */
#define OFF_CKSUM        (OFF_PAYLOAD + MINIPC_CTRL_PAYLOAD)   /* 16：累加校验 */

#define AXIS_COUNT       4U   /* forward / strafe / yawrate / vertical */

/** @brief 物理发送函数类型：返回 1 = 已交给硬件，0 = 忙/失败。 */
typedef uint8_t (*MiniPC_SendFn)(const uint8_t *buf, uint16_t len);

/* [2] 内部状态 -------------------------------------------------------------- */

uint8_t MiniPC_Rx_Buf[MINIPC_RX_BUF_NUM];   /**< DMA 直接写入，判断/解包都从这里拿 */

/** 最近一帧（已滤波/死区）。业务代码统一经 MiniPC_GetCtrl() 只读访问。 */
static MiniPC_Ctrl_t    s_ctrl;
static int32_t          s_lpf[AXIS_COUNT]; /**< 低通状态，Q8 定点 */
static uint16_t         s_lost_checks;     /**< 连续多少次 Data_Check 没拿到合法帧 */
static MiniPC_SendFn    s_send;            /**< 物理发送通道，UART_Init 里绑定 */

/**
 * 接收累积区：跨 Data_Check 调用存活，把每次 IDLE 拿到的字节追加进来再扫描。
 * DMA 每次 IDLE 都从 MiniPC_Rx_Buf[0] 重启，没有这块累积区就无法拼接被切开的帧。
 */
static uint8_t          s_acc[MINIPC_RX_ACC_NUM];
static uint16_t         s_acc_len;         /**< 累积区里当前有效字节数 */
static MiniPC_AltFrameHook s_alt_hook;     /**< 旁路协议钩子（ANO 等），NULL 表示未注册 */

static uint8_t  MiniPC_UartSend(const uint8_t *buf, uint16_t len);
static bool     MiniPC_BindTransport(MiniPC_SendFn send_fn);
static uint16_t MiniPC_BuildAck(const MiniPC_Telemetry_t *tel, uint8_t *buf, uint16_t cap);

/* [3] 纯函数：校验 / 解包 / 数据处理 ----------------------------------------- */

/**
 * @brief  累加校验（低 8 位），只加数据区。
 * @note   协议正文写"所有字节相加"，但文档里唯一能验证的示例
 *         （7F F7 01 C1 0B 01..0B XX，XX = 0x42 = 1+2+…+11）证明只累加数据区，
 *         实测上位机发的 0xC1 也是这个算法。
 */
static uint8_t MiniPC_CalcChecksum(const uint8_t *payload, uint8_t len)
{
    uint32_t sum = 0U;
    uint8_t i;

    for (i = 0U; i < len; i++)
    {
        sum += payload[i];
    }
    return (uint8_t)(sum & 0xFFU);
}

/**
 * @brief  全帧累加校验（低 8 位）：帧头 ~ 数据区末尾全部相加，不含校验字节本身。
 * @note   实测上位机的 **0xC4** 用这种算法，而 0xC1 用"只累加数据区"。
 *         两种算法同时支持，才不会把 0xC4 误判成噪声。
 */
static uint8_t MiniPC_CalcChecksumFull(const uint8_t *frame, uint8_t plen)
{
    uint32_t sum = 0U;
    uint16_t k;

    for (k = 0U; k < (uint16_t)(OFF_PAYLOAD + plen); k++)
    {
        sum += frame[k];
    }
    return (uint8_t)(sum & 0xFFU);
}

/**
 * @brief  通用帧识别：不限定功能码，只要帧头 + 长度合理 + 校验（两种算法任一）通过就算合法。
 * @param  buf   帧起点
 * @param  avail 从 buf 起可读的字节数
 * @param  total 出参：整帧字节数（仅返回 true 时有效）
 * @retval true = 这里是一帧合法的非 0xC1 帧
 */
static bool MiniPC_FrameIsGeneric(const uint8_t *buf, uint16_t avail, uint16_t *total)
{
    uint8_t  plen;
    uint16_t len;
    uint8_t  ck;

    if ((buf[OFF_HEAD0] != MINIPC_HEAD0) || (buf[OFF_HEAD1] != MINIPC_HEAD1)) { return false; }

    plen = buf[OFF_LEN];
    if ((plen < 1U) || (plen > MINIPC_GENERIC_MAX_PAYLOAD)) { return false; }

    len = (uint16_t)(5U + plen + 1U);
    if (avail < len) { return false; }

    ck = buf[OFF_PAYLOAD + plen];
    if ((ck == MiniPC_CalcChecksum(&buf[OFF_PAYLOAD], plen)) ||
        (ck == MiniPC_CalcChecksumFull(buf, plen)))
    {
        *total = len;
        return true;
    }
    return false;
}

/**
  * @brief  从 buf 起点开始，判断这里是不是一帧合法的下行控制帧。
  * @note   协议没有固定帧尾，最后一字节是累加校验，所以"判帧尾"就是"比对校验和"。
  *         调用方保证 buf 里至少有 MINIPC_CTRL_FRAME 字节可读。
  */
static bool MiniPC_FrameIsValidAt(const uint8_t *buf)
{
    if ((buf[OFF_HEAD0] != MINIPC_HEAD0) || (buf[OFF_HEAD1] != MINIPC_HEAD1)) { return false; }
    if ((buf[OFF_ADDR] != MINIPC_ADDR) || (buf[OFF_FUNC] != MINIPC_FUNC_CTRL)) { return false; }
    if (buf[OFF_LEN] != MINIPC_CTRL_PAYLOAD) { return false; }

    return (buf[OFF_CKSUM] == MiniPC_CalcChecksum(&buf[OFF_PAYLOAD], MINIPC_CTRL_PAYLOAD));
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
  */
static int16_t MiniPC_Lpf(int32_t *state, int16_t x)
{
    *state += ((((int32_t)x << 8) - *state) * (int32_t)MINIPC_LPF_ALPHA_Q8) >> 8;
    return (int16_t)((*state + 128) >> 8);
}

/** 死区：绝对值小于 MINIPC_DEADBAND 的量当作 0，消手抖。 */
static int16_t MiniPC_Deadzone(int16_t v)
{
    if ((v > -(int16_t)MINIPC_DEADBAND) && (v < (int16_t)MINIPC_DEADBAND)) { return 0; }
    return v;
}

/**
  * @brief  11 字节原始载荷 -> 结构化字段（成对字节合成有符号量，再做滤波与死区）。
  */
static void MiniPC_Decode(const uint8_t *p, MiniPC_Ctrl_t *out)
{
    /* 映射：成对字节 -> ±1000 */
    out->forward  = MiniPC_MixSigned(p[0], p[1]);   /* B1 前进 / B2 后退                 */
    out->strafe   = MiniPC_MixSigned(p[3], p[2]);   /* B3 左平移 / B4 右平移，正方向为右 */
    out->yawrate  = MiniPC_MixSigned(p[5], p[4]);   /* B5 左转 / B6 右转，正方向为右转   */
    out->vertical = MiniPC_MixSigned(p[6], p[7]);   /* B7 上升 / B8 下降，正方向为上升   */

    /* 数据处理：先滤波，后死区 */
    out->forward  = MiniPC_Deadzone(MiniPC_Lpf(&s_lpf[0], out->forward));
    out->strafe   = MiniPC_Deadzone(MiniPC_Lpf(&s_lpf[1], out->strafe));
    out->yawrate  = MiniPC_Deadzone(MiniPC_Lpf(&s_lpf[2], out->yawrate));
    out->vertical = MiniPC_Deadzone(MiniPC_Lpf(&s_lpf[3], out->vertical));

    /* 开关量不滤波，原样取位 */
    out->depth_hold = ((p[8] & MINIPC_STAT_DEPTH_HOLD) != 0U) ? 1U : 0U;
    out->stabilize  = ((p[8] & MINIPC_STAT_STABILIZE)  != 0U) ? 1U : 0U;
    out->light      = p[9];
}

/**
  * @brief  把新到的字节追加进累积区，然后从中扫描出所有完整的合法帧。
  * @param  src       本次 IDLE 收到的字节
  * @param  len       字节数
  * @param  any_frame 出参：true = 本次至少识别出任意功能码的合法帧
  * @retval true = 本次至少解析出一帧 0xC1 控制帧
  * @note   扫描策略（协议无帧尾，靠帧头 + 长度 + 校验定位）：
  *            - 帧头 0x7F 0xF7 对不上 → 跳 1 字节继续找（噪声 / 上一次残留的半帧）
  *            - 帧头对得上但后续字段或校验不过 → 跳 1 字节继续找，
  *              不能直接跳 17：真正的帧头可能就在这个假帧头后面 1~2 字节
  *            - 全部通过 → 解码，消耗 17 字节
  *          扫完后把不足一帧的尾巴挪到累积区开头，留给下一次拼接（处理断帧）。
  */
static bool MiniPC_ScanAccumulated(const uint8_t *src, uint16_t len, bool *any_frame)
{
    uint16_t i = 0U;
    bool     got = false;

    *any_frame = false;

    /* ---- 1. 追加：累积区放不下时丢弃最旧的数据，保证最新字节一定能进 ---- */
    if (len > (uint16_t)(MINIPC_RX_ACC_NUM - s_acc_len))
    {
        uint16_t room = (uint16_t)(MINIPC_RX_ACC_NUM - s_acc_len);
        uint16_t drop = (uint16_t)(len - room);

        /* 丢掉的必然是"还没凑成帧的旧尾巴"，属于链路异常 */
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
    if (len > 0U)
    {
        memcpy(&s_acc[s_acc_len], src, (size_t)len);
        s_acc_len = (uint16_t)(s_acc_len + len);
    }

    /* ---- 2. 扫描：只要剩余字节还够一帧，就尝试在 i 处成帧 ----
       有旁路钩子时把门槛降到 8（ANO 命令帧最短 11 字节），
       但要保证 0xC1 严格校验只在字节够 17 时执行。 */
    while ((uint16_t)(s_acc_len - i) >= ((s_alt_hook != NULL) ? 8U : MINIPC_CTRL_FRAME))
    {
        uint16_t avail = (uint16_t)(s_acc_len - i);
        uint16_t total = 0U;
        bool     hdr   = ((s_acc[i] == MINIPC_HEAD0) && (s_acc[i + OFF_HEAD1] == MINIPC_HEAD1));

        /* ---- A. 0xC1 主控制帧：严格校验（需 17 字节）---- */
        if ((avail >= MINIPC_CTRL_FRAME) && MiniPC_FrameIsValidAt(&s_acc[i]))
        {
            MiniPC_Decode(&s_acc[i + OFF_PAYLOAD], &s_ctrl);

            i = (uint16_t)(i + MINIPC_CTRL_FRAME);
            got        = true;
            *any_frame = true;
            continue;
        }

        /* ---- B. 其他功能码：通用识别（两种校验算法都认），合法就整帧跳过 ----
           不逐字节走，否则 0xC4 的 21 字节会被反复当成假帧头去试，
           还可能把帧内巧合出现的 0x7F 0xF7 当成新帧头。 */
        if (hdr && MiniPC_FrameIsGeneric(&s_acc[i], avail, &total))
        {
            i = (uint16_t)(i + total);
            /* 0xC4 等其他功能码同样证明"链路是活的"，必须计入链路跟踪 */
            *any_frame = true;
            continue;
        }

        /* ---- B2. 旁路协议（ANO 0xAA 帧）：交给注册钩子解析并整帧跳过 ----
           ANO 帧不计入 MiniPC 的链路跟踪（两条链路独立判活）。 */
        if (s_alt_hook != NULL)
        {
            uint16_t used = s_alt_hook(&s_acc[i], avail);
            if (used > 0U)
            {
                i = (uint16_t)(i + used);
                continue;
            }
        }

        /* ---- C. 都不是：噪声或假帧头，只跳 1 字节 ----
           不能直接跳一整帧：真正的帧头可能就在这个假帧头后面 1~2 字节。 */
        i++;
    }

    /* ---- 3. 把没用掉的尾巴挪到开头，等下一次拼接 ---- */
    if (i > 0U)
    {
        s_acc_len = (uint16_t)(s_acc_len - i);
        if (s_acc_len > 0U)
        {
            memmove(&s_acc[0], &s_acc[i], (size_t)s_acc_len);
        }
    }

    return got;
}

/**
  * @brief  链路状态跟踪：拿到合法帧就清计数，否则累加；超过阈值判失联。
  * @note   设备层拿不到系统 tick，所以用"被调用了多少次"计时，调用方必须周期调用。
  */
static void MiniPC_TrackLink(bool frame_ok)
{
    if (frame_ok)
    {
        s_lost_checks = 0U;
    }
    else if (s_lost_checks < MINIPC_LINK_LOST_CHECKS)
    {
        s_lost_checks++;
    }
    s_ctrl.linked = (s_lost_checks < MINIPC_LINK_LOST_CHECKS) ? 1U : 0U;
}

/** 复位滤波/链路状态（上电或重连时）。 */
static void MiniPC_ResetState(void)
{
    memset(&s_ctrl, 0, sizeof(s_ctrl));
    memset(s_lpf, 0, sizeof(s_lpf));
    memset(s_acc, 0, sizeof(s_acc));
    s_acc_len     = 0U;
    s_lost_checks = MINIPC_LINK_LOST_CHECKS;   /* 开机先当失联，收到第一帧才算连上 */
}

/* [4] 接收接口 -------------------------------------------------------------- */

void MiniPC_UART_Init(void)
{
    MiniPC_ResetState();
    (void)MiniPC_BindTransport(MiniPC_UartSend);   /* 默认发送通道 = USART6 */
    BSP_UART_RegisterRx(MINIPC_PORT, MiniPC_Rx_Buf, MINIPC_RX_BUF_NUM);
}

void MiniPC_SetAltHook(MiniPC_AltFrameHook hook)
{
    s_alt_hook = hook;
}

bool MiniPC_Data_Check(void)
{
    uint16_t len = 0U;
    bool     frame_ok  = false;
    bool     any_frame = false;

    /* TakeFrame 只给"有没有新字节 + 长度"，数据在 MiniPC_Rx_Buf 里。
       这里不要求长度恰好 17：粘包、断帧、噪声前缀都交给扫描函数处理。 */
    if (BSP_UART_TakeFrame(MINIPC_PORT, &len))
    {
        frame_ok = MiniPC_ScanAccumulated(MiniPC_Rx_Buf, len, &any_frame);
    }

    /* 链路跟踪用 any_frame（任意合法帧），不是 frame_ok（仅 0xC1）。
       上位机 0xC1 频率低时，只看 0xC1 会误判失联。
       没帧也要调，否则永远判不了失联。 */
    MiniPC_TrackLink(any_frame);
    return frame_ok;
}

const MiniPC_Ctrl_t *MiniPC_GetCtrl(void) { return &s_ctrl; }

/* [5] 发送接口 -------------------------------------------------------------- */

static bool MiniPC_BindTransport(MiniPC_SendFn send_fn)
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

static uint16_t MiniPC_EncodeAngle(float deg)     { return MiniPC_ScaleToU16(deg,     MINIPC_ANGLE_OFFSET_DEG, MINIPC_ANGLE_SCALE); }
static uint16_t MiniPC_EncodeDepth(float depth_m) { return MiniPC_ScaleToU16(depth_m, MINIPC_DEPTH_OFFSET_M,  MINIPC_DEPTH_SCALE); }
static uint16_t MiniPC_EncodeTemp(float temp_c)   { return MiniPC_ScaleToU16(temp_c,  MINIPC_TEMP_OFFSET_C,   MINIPC_TEMP_SCALE);  }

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

/** 组一帧 0xD1（13 字节）到 buf，返回写入字节数；参数不合法返回 0。 */
static uint16_t MiniPC_BuildAck(const MiniPC_Telemetry_t *tel, uint8_t *buf, uint16_t cap)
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
    buf[12] = MiniPC_CalcChecksum(&buf[5], MINIPC_ACK_PAYLOAD);

    return MINIPC_ACK_FRAME;
}

bool MiniPC_SendRaw(const uint8_t *buf, uint16_t len)
{
    if ((buf == NULL) || (len == 0U) || (s_send == NULL)) { return false; }
    return (s_send(buf, len) == 1U);
}

bool MiniPC_SendAck(const MiniPC_Telemetry_t *tel)
{
    uint8_t  frame[MINIPC_ACK_FRAME];
    uint16_t n;

    if ((tel == NULL) || (s_send == NULL)) { return false; }   /* 参数错 / 通道未绑定 */

    n = MiniPC_BuildAck(tel, frame, (uint16_t)sizeof(frame));
    if (n == 0U) { return false; }

    return (s_send(frame, n) == 1U);   /* 上一帧还没发完时返回 false */
}
