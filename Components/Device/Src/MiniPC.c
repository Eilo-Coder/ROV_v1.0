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
#include "cmsis_os2.h"
#include "app_config.h"
#include "bsp_uart.h"
#include <stddef.h>
#include <math.h>
#include <string.h>

/* [1] 帧内偏移 -------------------------------------------------------------- */

#define MINIPC_PORT            BSP_UART_6   /* 上位机接在 USART6 PC6/PC7 */

_Static_assert(MINIPC_ACK_FRAME <= BSP_UART_TX_MAX, "D1 exceeds UART TX buffer");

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

uint8_t MiniPC_Rx_Buf[MINIPC_RX_BUF_NUM];   /**< 任务侧读缓冲：BSP_UART_Read() 把环形缓冲里的字节拷到这里 */

/** 最近一帧（已滤波/死区）。业务代码统一经 MiniPC_GetCtrl() 只读访问。 */
static MiniPC_Ctrl_t    s_ctrl;
static int32_t          s_lpf[AXIS_COUNT]; /**< 低通状态，Q8 定点 */
static uint32_t s_link_tick, s_aux_tick, s_partial_tick;
static bool s_aux_active;
static MiniPC_SendFn    s_send;            /**< 物理发送通道，UART_Init 里绑定 */

/**
 * 接收累积区：跨 Data_Check 调用存活，把每次读到的字节追加进来再扫描。
 * BSP 的环形缓冲只保证"字节不丢"，不保证"一帧完整"，所以断帧、粘包都在这里拼接。
 */
static uint8_t          s_acc[MINIPC_RX_ACC_NUM];
static uint16_t         s_acc_len;         /**< 累积区里当前有效字节数 */
static MiniPC_AltFrameHook s_alt_hook;     /**< 旁路协议钩子（ANO 等），NULL 表示未注册 */

/* ---- 调试镜像（全局，watch 用，不参与任何业务逻辑） --------------------------
   s_ctrl / s_acc_len 都是 static，换调试器或换文件作用域时 watch 不到，
   这里每周期把它们拷到全局变量里，调试器里直接写名字就能看。 */

MiniPC_Ctrl_t g_dbg_ctrl;      /**< s_ctrl 的镜像：forward/strafe/yawrate/vertical/light/linked */
uint16_t      g_dbg_acc_len;   /**< 累积区当前有效字节数 */
uint16_t      g_dbg_read_len;  /**< 最近一次 BSP_UART_Read() 取到的字节数（0 = 本周期无新字节） */
uint32_t      g_dbg_c1_cnt;    /**< 累计解析出的 0xC1 控制帧数 */
uint32_t      g_dbg_any_cnt;   /**< 累计识别出的任意合法帧数（含 0xC4） */

/* ---- 第二轮调试：区分"上位机发的是 0xC4"和"0xC1 校验算法不匹配" ----------------
   any_cnt 涨但 c1_cnt 不涨时，看下面这几个：
     g_dbg_last_func == 0xC1 且 g_dbg_c1_fail_cnt > 0  -> 上位机在发 0xC1，是校验算法对不上
     g_dbg_last_func == 0xC4                            -> 上位机压根没发 0xC1
     g_dbg_head_cnt == 0                                -> 一帧都没收到，物理层问题
     g_dbg_noise_cnt 很大                               -> 字节在到达帧头前就被逐个丢掉了 */
uint32_t g_dbg_head_cnt;     /**< 扫描时命中 0x7F 0xF7 帧头的次数 */
uint32_t g_dbg_c1_fail_cnt;  /**< 0x7F F7 01 C1 0B 字段全对、但严格校验不过的次数 */
uint32_t g_dbg_noise_cnt;    /**< 被当成噪声 / 假帧头逐字节跳过的次数 */
uint8_t  g_dbg_last_func;    /**< 最近一帧的功能码 */
uint8_t  g_dbg_last_addr;    /**< 最近一帧的地址字节 */
uint8_t  g_dbg_last_plen;    /**< 最近一帧的数据长度字节 */
uint8_t  g_dbg_last_ck;      /**< 最近一帧里带的校验字节 */
uint8_t  g_dbg_ck_pay;       /**< 按"只累加数据区"算出的校验值 */
uint8_t  g_dbg_ck_full;      /**< 按"全帧累加"算出的校验值 */
uint16_t g_dbg_frame_len;    /**< g_dbg_frame 里有效字节数 */
uint8_t  g_dbg_frame[40];    /**< 最近一帧被识别时的原始字节 */

/* ---- 第三轮调试：0xC1 已能解析，但四个轴恒为 0（帧里 B1~B8 全 0）----------------
   这说明下位机链路已经通了，摇杆值要么上位机没填进 0xC1 的 B1~B8，
   要么放在了**另一帧**里（比如地址 0x02 / 0x03 的左/右主手帧）。
   下面这组变量把"链路上的全部流量"摊开，看一眼就知道摇杆值在哪：
     g_dbg_raw       -> 最近一次从环形缓冲读到的原始字节，不区分帧，看链路全貌
     g_dbg_c1_frame  -> 最近一帧 0xC1，[5..12] 就是 B1~B8 四个轴
     g_dbg_oth_frame -> 最近一帧**非 0xC1** 的合法帧（地址/功能码/整帧原始字节）
     g_dbg_oth_cnt   -> 非 0xC1 帧累计次数；涨得快说明上位机在发别的帧 */
uint8_t  g_dbg_raw[64];       /**< 最近一次 BSP_UART_Read() 读到的原始字节（不区分帧） */
uint16_t g_dbg_raw_len;       /**< g_dbg_raw 里有效字节数 */
uint8_t  g_dbg_c1_frame[17];  /**< 最近一帧 0xC1 原始字节：[5..12] = B1~B8 四个轴 */
uint8_t  g_dbg_oth_frame[32]; /**< 最近一帧非 0xC1 合法帧的原始字节 */
uint16_t g_dbg_oth_len;       /**< g_dbg_oth_frame 里有效字节数 */
uint8_t  g_dbg_oth_addr;      /**< 最近一帧非 0xC1 帧的地址字节 */
uint8_t  g_dbg_oth_func;      /**< 最近一帧非 0xC1 帧的功能码 */
uint32_t g_dbg_oth_cnt;       /**< 非 0xC1 合法帧累计次数 */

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
 * @note   **实测上位机的 0xC1 和 0xC4 都用这种算法**：
 *         0xC1 实测帧 7F F7 01 C1 0B | 00×8 02 1D 00 | 62，
 *         0x7F+0xF7+0x01+0xC1+0x0B+0x02+0x1D = 0x262 → 0x62，与帧内校验字节吻合。
 *         协议文档正文写"所有字节相加"（即本算法），但示例 0x42 只能由"只加数据区"推出，
 *         两者矛盾；两种算法同时支持才不会误判。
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
  * @brief  调试用：把最近一帧的原始字节和头部字段存进全局镜像。
  * @param  buf  帧起点
  * @param  len  整帧字节数
  * @note   只在识别出帧（或疑似 0xC1 帧）时调用，覆盖式保存最后一次。
  */
static void g_dbg_capture(const uint8_t *buf, uint16_t len)
{
    uint16_t n = (uint16_t)((len < sizeof(g_dbg_frame)) ? len : sizeof(g_dbg_frame));

    memcpy(g_dbg_frame, buf, (size_t)n);
    g_dbg_frame_len = n;
    g_dbg_last_addr = buf[OFF_ADDR];
    g_dbg_last_func = buf[OFF_FUNC];
    g_dbg_last_plen = buf[OFF_LEN];
}

/**
  * @brief  从 buf 起点开始，判断这里是不是一帧合法的下行控制帧。
  * @note   协议没有固定帧尾，最后一字节是累加校验，所以"判帧尾"就是"比对校验和"。
  *         调用方保证 buf 里至少有 MINIPC_CTRL_FRAME 字节可读。
  *
  *         **校验算法两种都认**（协议文档正文写"所有字节相加"，示例 0x42 却只能由
  *         "只加数据区"推出，两者自相矛盾）：
  *           - 全帧累加：帧头 ~ 数据区末尾全部相加（不含校验字节本身）
  *           - 只加数据区：B1+…+B11
  *         实测上位机发的 0xC1 用的是**全帧累加**：
  *         7F F7 01 C1 0B | 00×8 02 1D 00 | 62，0x7F+0xF7+0x01+0xC1+0x0B+0x02+0x1D = 0x262 → 0x62 ✓
  *         而旧实现只认"只加数据区"（算出 0x1F），所以 0xC1 帧永远校验不过，
  *         表现就是 any_cnt 涨、c1_cnt 恒 0、四个轴恒 0。
  */
static bool MiniPC_FrameIsValidAt(const uint8_t *buf)
{
    uint8_t ck;

    if ((buf[OFF_HEAD0] != MINIPC_HEAD0) || (buf[OFF_HEAD1] != MINIPC_HEAD1)) { return false; }
    if ((buf[OFF_ADDR] != MINIPC_ADDR) || (buf[OFF_FUNC] != MINIPC_FUNC_CTRL)) { return false; }
    if (buf[OFF_LEN] != MINIPC_CTRL_PAYLOAD) { return false; }

    ck = buf[OFF_CKSUM];
    return (ck == MiniPC_CalcChecksumFull(buf, MINIPC_CTRL_PAYLOAD)) ||
           (ck == MiniPC_CalcChecksum(&buf[OFF_PAYLOAD], MINIPC_CTRL_PAYLOAD));
}

/**
  * @brief  成对字节合成有符号量：正=pos 字节，负=neg 字节。
  * @note   协议规定前进/后退互斥（一方非零另一方为 0），直接相减即可；
  *         用 int32 中间量避免 255*1000 溢出 int16。
  */
static int16_t MiniPC_MixSigned(uint8_t pos, uint8_t neg)
{
    _Static_assert(MINIPC_MOTION_FULL_SCALE > 0 && MINIPC_MOTION_FULL_SCALE <= 255,
                   "Invalid C1 motion range");
    int32_t d = (((int32_t)pos - (int32_t)neg) * 1000) / MINIPC_MOTION_FULL_SCALE;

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
static int16_t MiniPC_Lpf(int32_t *state, int16_t x, int32_t alpha)
{
    if (x == 0) { *state = 0; return 0; }
    *state += ((((int32_t)x * 256) - *state) * alpha) >> 8;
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

    /* 数据处理：先滤波，后死区。
       回中只描述四个摇杆，定深/自稳开关不参与：否则定深期间永远不是回中帧，
       安全门禁一旦因传感器抖动复位，就再也无法重新放行。 */
    out->neutral = (MiniPC_Deadzone(out->forward) == 0 && MiniPC_Deadzone(out->strafe) == 0 &&
                    MiniPC_Deadzone(out->yawrate) == 0 && MiniPC_Deadzone(out->vertical) == 0);
    if (out->neutral) { memset(s_lpf, 0, sizeof(s_lpf)); }
    out->forward  = MiniPC_Deadzone(MiniPC_Lpf(&s_lpf[0], out->forward, MINIPC_LPF_ALPHA_Q8));
    out->strafe   = MiniPC_Deadzone(MiniPC_Lpf(&s_lpf[1], out->strafe, MINIPC_LPF_ALPHA_Q8));
    out->yawrate  = MiniPC_Deadzone(MiniPC_Lpf(&s_lpf[2], out->yawrate, MINIPC_LPF_ALPHA_Q8));
    out->vertical = MiniPC_Deadzone(MiniPC_Lpf(&s_lpf[3], out->vertical, MINIPC_VERTICAL_ALPHA_Q8));

    /* 开关量不滤波，原样取位 */
    out->depth_hold = ((p[8] & MINIPC_STAT_DEPTH_HOLD) != 0U) ? 1U : 0U;
    out->stabilize  = ((p[8] & MINIPC_STAT_STABILIZE)  != 0U) ? 1U : 0U;
    if (!s_aux_active) { out->light = p[9]; }
}

/**
  * @brief  把新到的字节追加进累积区，然后从中扫描出所有完整的合法帧。
  * @param  src       本次 BSP_UART_Read() 读到的字节
  * @param  len       字节数
  * @param  any_frame 出参：true = 本次至少识别出任意功能码的合法帧
  * @retval true = 本次至少解析出一帧 0xC1 控制帧
  * @note   扫描策略（协议无帧尾，靠帧头 + 长度 + 校验定位）：
  *            - 帧头 0x7F 0xF7 对不上 → 跳 1 字节继续找（噪声 / 上一次残留的半帧）
  *            - 帧头对得上、长度字节也合理，但字节还没到齐 → **break 保留尾巴**，
  *              等下一次拼接（绝不能 i++，那会把帧头吃掉，这一帧永久丢失）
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

        if (hdr) { g_dbg_head_cnt++; }   /* 调试：帧头命中次数 */

        /* ---- A. 0xC1 主控制帧：严格校验（需 17 字节）---- */
        if ((avail >= MINIPC_CTRL_FRAME) && MiniPC_FrameIsValidAt(&s_acc[i]))
        {
            g_dbg_capture(&s_acc[i], MINIPC_CTRL_FRAME);   /* 调试：存最近一帧原始字节 */
            memcpy(g_dbg_c1_frame, &s_acc[i], MINIPC_CTRL_FRAME);   /* 调试：专存 0xC1，看 B1~B8 */
            MiniPC_Decode(&s_acc[i + OFF_PAYLOAD], &s_ctrl);

            i = (uint16_t)(i + MINIPC_CTRL_FRAME);
            got        = true;
            *any_frame = true;
            continue;
        }

        /* ---- A2. 调试：字段全对（7F F7 01 C1 0B）但严格校验不过 ----
           命中这里就说明上位机在发 0xC1，只是校验算法与"只加数据区"不一致。
           把帧里的校验字节和两种算法算出的值都存下来，直接比对就知道该改哪个。 */
        if ((avail >= MINIPC_CTRL_FRAME) &&
            (s_acc[i + OFF_ADDR] == MINIPC_ADDR) &&
            (s_acc[i + OFF_FUNC] == MINIPC_FUNC_CTRL) &&
            (s_acc[i + OFF_LEN]  == MINIPC_CTRL_PAYLOAD))
        {
            g_dbg_c1_fail_cnt++;
            g_dbg_capture(&s_acc[i], MINIPC_CTRL_FRAME);
            g_dbg_last_ck  = s_acc[i + OFF_CKSUM];
            g_dbg_ck_pay   = MiniPC_CalcChecksum(&s_acc[i + OFF_PAYLOAD], MINIPC_CTRL_PAYLOAD);
            g_dbg_ck_full  = MiniPC_CalcChecksumFull(&s_acc[i], MINIPC_CTRL_PAYLOAD);
        }

        /* ---- B. 其他功能码：通用识别（两种校验算法都认），合法就整帧跳过 ----
           不逐字节走，否则 0xC4 的 21 字节会被反复当成假帧头去试，
           还可能把帧内巧合出现的 0x7F 0xF7 当成新帧头。 */
        if (hdr && MiniPC_FrameIsGeneric(&s_acc[i], avail, &total))
        {
            uint16_t n = (uint16_t)((total < sizeof(g_dbg_oth_frame)) ? total : sizeof(g_dbg_oth_frame));

            g_dbg_capture(&s_acc[i], total);   /* 调试：记下它到底是哪个功能码 */
            /* 调试：单独存一帧非 0xC1 的帧，看摇杆值是不是被放在这类帧里 */
            memcpy(g_dbg_oth_frame, &s_acc[i], (size_t)n);
            g_dbg_oth_len  = n;
            g_dbg_oth_addr = s_acc[i + OFF_ADDR];
            g_dbg_oth_func = s_acc[i + OFF_FUNC];
            g_dbg_oth_cnt++;
            /* 辅助灯光扩展帧。仅接受指定地址、长度、百分比和整帧校验。 */
            const uint8_t *f = &s_acc[i];
            if (f[OFF_ADDR] == 6U && f[OFF_FUNC] == 0xC4U && f[OFF_LEN] == 15U &&
                f[10] <= 100U && f[20] == MiniPC_CalcChecksumFull(f, 15U))
            {
                s_ctrl.light = (uint8_t)((f[10] * 255U + 50U) / 100U);
                s_aux_tick = osKernelGetTickCount();
                s_aux_active = true;
            }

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
            if (used == MINIPC_ALT_NEED_MORE)
            {
                break;   /* 钩子确认是本协议的帧头，但字节还没到齐：保留尾巴 */
            }
            if (used > 0U)
            {
                i = (uint16_t)(i + used);
                continue;
            }
        }

        /* ---- C. 半帧保护：帧头对得上、长度字节也合理，但字节还没到齐 ----
           ⚠️ 必须 break 保留尾巴等下一次拼接。写成 i++ 会把帧头 7F F7 跳过去，
           循环结束后尾巴前移，这一帧就永久丢了（补齐剩余字节也拼不回完整帧）。
           旧实现就栽在这里：注册了 ANO 钩子后循环门槛是 8 字节，
           尾部 8~16 字节的半帧会一路走到分支 D 被逐字节吃掉。 */
        if (hdr)
        {
            uint8_t  plen = s_acc[i + OFF_LEN];
            uint16_t need = (uint16_t)(OFF_PAYLOAD + (uint16_t)plen + 1U);

            if ((plen >= 1U) && (plen <= MINIPC_GENERIC_MAX_PAYLOAD) && (avail < need))
            {
                break;
            }
        }

        /* ---- D. 都不是：噪声或假帧头，只跳 1 字节 ----
           不能直接跳一整帧：真正的帧头可能就在这个假帧头后面 1~2 字节。 */
        g_dbg_noise_cnt++;   /* 调试：被逐字节丢掉的次数，持续增长说明字节在到达帧头前就没了 */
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

/** 复位滤波/链路状态（上电或重连时）。 */
static void MiniPC_ResetState(void)
{
    memset(&s_ctrl, 0, sizeof(s_ctrl));
    memset(s_lpf, 0, sizeof(s_lpf));
    memset(s_acc, 0, sizeof(s_acc));
    s_acc_len     = 0U;
    s_aux_active = false;
}

/* [4] 接收接口 -------------------------------------------------------------- */

void MiniPC_UART_Init(void)
{
    MiniPC_ResetState();
    (void)MiniPC_BindTransport(MiniPC_UartSend);   /* 默认发送通道 = USART6 */
    BSP_UART_RegisterRx(MINIPC_PORT);              /* 环形缓冲由 BSP 内部持有 */
}

void MiniPC_SetAltHook(MiniPC_AltFrameHook hook)
{
    s_alt_hook = hook;
}

bool MiniPC_Data_Check(void)
{
    uint32_t now = osKernelGetTickCount();
    bool got = false;
    uint16_t total = 0U;
    if (now - s_link_tick >= MINIPC_LINK_TIMEOUT_MS) { s_ctrl.linked = 0U; }
    if (s_aux_active && now - s_aux_tick >= MINIPC_LINK_TIMEOUT_MS)
    {
        s_aux_active = false;
        s_ctrl.light = 0U;
    }
    if (now - s_partial_tick >= SOURCE_STALE_MS) { s_acc_len = 0U; }
    if (s_ctrl.motion_valid && now - s_ctrl.motion_tick >= SOURCE_STALE_MS)
    {
        s_ctrl.motion_valid = s_ctrl.neutral = 0U;
        s_ctrl.forward = s_ctrl.strafe = s_ctrl.yawrate = s_ctrl.vertical = 0;
        s_ctrl.depth_hold = s_ctrl.stabilize = 0U;
        memset(s_lpf, 0, sizeof(s_lpf));
    }

    /* 单轮有界，最多读一个环形缓冲，连续流也会让出 CPU。 */
    for (unsigned k = 0; k < BSP_UART_RX_RING_SIZE / MINIPC_RX_BUF_NUM; k++)
    {
        uint16_t len = BSP_UART_Read(MINIPC_PORT, MiniPC_Rx_Buf, sizeof(MiniPC_Rx_Buf));
        if (len == 0U) { break; }
        total += len;
        s_partial_tick = now;
        g_dbg_raw_len = len < sizeof(g_dbg_raw) ? len : sizeof(g_dbg_raw);
        memcpy(g_dbg_raw, MiniPC_Rx_Buf, g_dbg_raw_len);
        bool any = false;
        if (MiniPC_ScanAccumulated(MiniPC_Rx_Buf, len, &any))
        {
            s_ctrl.motion_valid = 1U;
            s_ctrl.motion_tick = now;
            got = true;
            g_dbg_c1_cnt++;
        }
        if (any)
        {
            s_ctrl.linked = 1U;
            s_link_tick = now;
            g_dbg_any_cnt++;
        }
        if (len < sizeof(MiniPC_Rx_Buf)) { break; }
    }
    g_dbg_read_len = total;
    g_dbg_acc_len = s_acc_len;
    g_dbg_ctrl = s_ctrl;
    return got;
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

#if MINIPC_SHORT_ACK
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

#else
/* 2603 的 36 字节载荷。显式写线序，不依赖编译器的结构体对齐。 */
static void put_le32(uint8_t *p, uint32_t value)
{
    for (unsigned i = 0; i < 4; ++i) p[i] = (uint8_t)(value >> (8U * i));
}

static void put_float(uint8_t *p, float value)
{
    _Static_assert(sizeof(float) == 4, "GST requires float32");
    uint32_t bits = 0;
    if (isfinite(value)) memcpy(&bits, &value, sizeof(bits));
    put_le32(p, bits);
}

static uint8_t encode_u8(float x)
{
    if (!isfinite(x) || x <= 0.0f) return 0;
    return x >= 255.0f ? 255U : (uint8_t)(x + 0.5f);
}

static uint16_t MiniPC_BuildAck(const MiniPC_Telemetry_t *tel, uint8_t *buf, uint16_t cap)
{
    if (!tel || !buf || cap < MINIPC_ACK_FRAME) return 0;
    buf[0] = MINIPC_HEAD0;
    buf[1] = MINIPC_HEAD1;
    buf[2] = MINIPC_ADDR;
    buf[3] = MINIPC_FUNC_ACK;
    buf[4] = MINIPC_ACK_PAYLOAD;
    /* GST 对首字段除以 100。水面压力噪声可能产生微小负值。 */
    float cm = tel->depth_m * 100.0f;
    int32_t depth = isfinite(cm) && cm > 0.0f && cm <= 40000.0f ? (int32_t)(cm + 0.5f) : 0;
    put_le32(buf + 5, (uint32_t)depth);
    put_float(buf + 9, tel->pitch_deg);
    put_float(buf + 13, tel->roll_deg);
    put_float(buf + 17, tel->yaw_deg);
    for (unsigned i=0; i<3; ++i) put_float(buf + 21 + 4*i, tel->accel[i]);
    for (unsigned i=0; i<4; ++i)
    {
        int v = tel->servo[i];
        buf[33+i] = (uint8_t)(v < -128 ? -128 : v > 127 ? 127 : v);
    }
    buf[37] = tel->led[0];
    buf[38] = tel->led[1];
    buf[39] = encode_u8(tel->temp_c);
    buf[40] = encode_u8(tel->voltage * 10.0f);
    buf[41] = MiniPC_CalcChecksumFull(buf, MINIPC_ACK_PAYLOAD);
    return MINIPC_ACK_FRAME;
}
#endif

uint8_t g_dbg_d1_last[MINIPC_ACK_FRAME];
volatile uint32_t g_dbg_d1_sent;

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

    if (s_send(frame, n) != 1U) return false;
    memcpy(g_dbg_d1_last, frame, n);
    ++g_dbg_d1_sent;
    return true;
}
