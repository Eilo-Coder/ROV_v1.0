/* TIM1/TIM3 每路独立 Normal DMA。MoveTask 是唯一发送者，TIM13 不启动。 */
#include "bsp_dshot.h"
#include "tim.h"
#include <math.h>
#include <string.h>

/* ========================== 协议时序常量 ========================== */

/**
 * DShot 位时序：电调靠高电平占空比区分 0/1，只要比例正确即可按分频缩放。
 * 与参考固件一致：ARR = BSP_DSHOT_BIT_PERIOD（位周期 = ARR + 1 = 91 个计数）。
 *   bit0 高电平 = BIT_0 个计数（约 1/3 周期）
 *   bit1 高电平 = BIT_1 个计数（约 2/3 周期）
 */
#define BSP_DSHOT_BIT_0            30U  /**< 逻辑 0 的高电平计数（约 1/3 位周期） */
#define BSP_DSHOT_BIT_1            60U  /**< 逻辑 1 的高电平计数（约 2/3 位周期） */
#define BSP_DSHOT_BIT_PERIOD       90U  /**< 写入 ARR 的值（与 2603 的 MOTOR_BITLENGTH 一致） */

/** 一帧 = 16 个数据位 + 2 个复位间隔（比较值写 0）。 */
#define BSP_DSHOT_FRAME_BITS       16U  /**< DShot 帧的数据位数 */
#define BSP_DSHOT_DMA_BUF_LEN      18U  /**< DMA 缓冲长度（16 数据位 + 2 复位间隔） */

/**
 * 目标定时器计数频率（载波）。
 * 位周期 91 个计数（ARR=90，与 2603 固件一致），所以 DShot 速率 = 载波 / 91：
 *   14 MHz / 91 ≈ 153.8 kHz (DSHOT150)
 *   28 MHz / 91 ≈ 307.7 kHz (DSHOT300)
 *   56 MHz / 91 ≈ 615.4 kHz (DSHOT600)
 */
#define BSP_DSHOT_CARRIER_150      14000000UL  /**< DShot150 目标载波频率（Hz） */
#define BSP_DSHOT_CARRIER_300      28000000UL  /**< DShot300 目标载波频率（Hz） */
#define BSP_DSHOT_CARRIER_600      56000000UL  /**< DShot600 目标载波频率（Hz） */

/** 定时器输入时钟（Hz）。TIM1 挂 APB2 = 168 MHz，TIM3 挂 APB1 = 84 MHz。 */
#define BSP_DSHOT_CLK_TIM1         168000000UL  /**< TIM1 输入时钟（Hz，挂 APB2） */
#define BSP_DSHOT_CLK_TIM3          84000000UL  /**< TIM3 输入时钟（Hz，挂 APB1） */

/* ========================== 通道映射表 ========================== */

/**
 * @brief 推进器索引 -> (定时器句柄, 通道, DMA 索引)。
 * @note  这是"哪个电机插在哪个引脚"的唯一真相来源。换接线只改这里。
 */
typedef struct
{
    TIM_HandleTypeDef *htim;
    uint32_t           channel;     /**< 定时器通道号 */
    uint32_t           dma_id;      /**< TIM_DMA_ID_CCx */
    uint32_t           dma_flag;    /**< TIM_DMA_CCx */
    volatile uint32_t *ccr;         /**< 该通道的比较寄存器地址 */
} BSP_DShot_Channel_t;

static BSP_DShot_Channel_t BSP_DShot_ChannelMap[BSP_DSHOT_MOTOR_COUNT];
static uint16_t            BSP_DShot_DmaBuf[BSP_DSHOT_MOTOR_COUNT][BSP_DSHOT_DMA_BUF_LEN];
static float               BSP_DShot_LpfPrev[BSP_DSHOT_MOTOR_COUNT];
static uint8_t             BSP_DShot_Ready;

uint8_t BSP_DShot_RateDowngraded;
uint16_t g_dbg_dshot_last[BSP_DSHOT_MOTOR_COUNT];
volatile uint32_t g_dbg_dshot_send_count;
volatile uint32_t g_dbg_dshot_done_count;
volatile uint32_t g_dbg_dshot_skip_count;
volatile uint32_t g_dbg_dshot_fault;

/* ========================== 内部函数 ========================== */

/**
 * @brief  按定时器真实时钟计算预分频值。
 * @param  timer_clock 该定时器的输入时钟（Hz）
 * @param  carrier     目标载波频率（Hz）
 * @return 预分频寄存器值（实际分频 = 返回值 + 1）
 * @note   TIM1 和 TIM3 的时钟不同（168 MHz / 84 MHz），必须逐个定时器算。
 */
static uint32_t BSP_DShot_CalcPrescaler(uint32_t timer_clock, uint32_t carrier)
{
    uint32_t psc = timer_clock / carrier;

    /* 四舍五入而不是直接截断，尽量贴近目标载波 */
    if ((timer_clock % carrier) >= (carrier / 2U))
    {
        psc += 1U;
    }

    return (psc > 0U) ? (psc - 1U) : 0U;
}

/**
 * @brief  构造 16 位 DShot 帧。
 * @param  value 11 位油门值（0~2047）
 * @return 含 CRC 的 16 位帧
 * @note   帧结构：11 位油门 + 1 位遥测请求 + 4 位 CRC。
 *         CRC 是把前 12 位按半字节（4 位一组）全部异或起来。
 *         遥测请求位固定为 0（本驱动没有遥测接收通道）。
 */
static uint16_t BSP_DShot_BuildPacket(uint16_t value)
{
    uint16_t packet;
    uint16_t crc = 0U;
    uint16_t data;

    if (value > BSP_DSHOT_MAX_THROTTLE)
    {
        value = BSP_DSHOT_MAX_THROTTLE;
    }

    packet = (uint16_t)(value << 1);   /* bit0 = 遥测请求，恒 0 */
    data   = packet;  /**< CRC 计算用的半字节数据 */

    for (uint8_t i = 0U; i < 3U; i++)
    {
        crc  ^= (uint16_t)(data & 0x000FU);
        data >>= 4;  /**< CRC 计算用的半字节数据 */
    }
    crc &= 0x000FU;

    return (uint16_t)((packet << 4) | crc);
}

/** @brief 把 16 位帧展开成 DMA 波形数组（高位先发，末尾补 2 个 0 作复位间隔）。 */
static void BSP_DShot_FillDmaBuf(uint16_t *buf, uint16_t value)
{
    uint16_t packet = BSP_DShot_BuildPacket(value);

    for (uint8_t i = 0U; i < BSP_DSHOT_FRAME_BITS; i++)
    {
        buf[i] = (packet & 0x8000U) ? BSP_DSHOT_BIT_1 : BSP_DSHOT_BIT_0;
        packet = (uint16_t)(packet << 1);  /**< 待发送的 16 位 DShot 帧 */
    }
    buf[16] = 0U;
    buf[17] = 0U;
}

/* 一旦传输出错，立即把出错通道比较值拉回零，其余路随后只发停机帧。
   故障锁存至复位，避免重复使用上一帧的非零比较值。 */
static void BSP_DShot_DmaDone(DMA_HandleTypeDef *hdma)
{
    for (unsigned i = 0; i < BSP_DSHOT_MOTOR_COUNT; ++i)
    {
        const BSP_DShot_Channel_t *ch = &BSP_DShot_ChannelMap[i];
        if (ch->htim->hdma[ch->dma_id] == hdma)
        {
            __HAL_TIM_DISABLE_DMA(ch->htim, ch->dma_flag);
            *ch->ccr = 0U;
            return;
        }
    }
}

static void BSP_DShot_DmaTcCallback(DMA_HandleTypeDef *hdma)
{
    BSP_DShot_DmaDone(hdma);
    g_dbg_dshot_done_count++;
}

static void BSP_DShot_DmaError(DMA_HandleTypeDef *hdma)
{
    g_dbg_dshot_fault = 1U;
    BSP_DShot_DmaDone(hdma);
}

static void BSP_DShot_Send(const uint16_t value[BSP_DSHOT_MOTOR_COUNT])
{
    if (!BSP_DShot_Ready) { return; }
    uint32_t mask1 = 0U, mask3 = 0U;
    /* 整组预检，不能在某一路仍被 DMA 使用时改写它的缓冲。 */
    for (unsigned i = 0; i < BSP_DSHOT_MOTOR_COUNT; ++i)
    {
        const BSP_DShot_Channel_t *ch = &BSP_DShot_ChannelMap[i];
        if (ch->htim->hdma[ch->dma_id]->State != HAL_DMA_STATE_READY)
        {
            g_dbg_dshot_skip_count++;
            g_dbg_dshot_fault = 1U;
            return;
        }
    }
    for (unsigned i = 0; i < BSP_DSHOT_MOTOR_COUNT; ++i)
    {
        const BSP_DShot_Channel_t *ch = &BSP_DShot_ChannelMap[i];
        DMA_HandleTypeDef *dma = ch->htim->hdma[ch->dma_id];
        /* NULL 只重发上一组已编码波形。DMA 预检通过后才可写缓冲。 */
        if (g_dbg_dshot_fault) BSP_DShot_FillDmaBuf(BSP_DShot_DmaBuf[i], 0U);
        else if (value != NULL) BSP_DShot_FillDmaBuf(BSP_DShot_DmaBuf[i], value[i]);
        if (HAL_DMA_Start_IT(dma, (uint32_t)BSP_DShot_DmaBuf[i], (uint32_t)ch->ccr,
                             BSP_DSHOT_DMA_BUF_LEN) != HAL_OK)
        {
            /* 定时器请求尚未开启，撤销本次已准备的 DMA，不发送半组指令。 */
            g_dbg_dshot_skip_count++;
            g_dbg_dshot_fault = 1U;
            for (unsigned j = 0; j < i; ++j)
            {
                const BSP_DShot_Channel_t *prev = &BSP_DShot_ChannelMap[j];
                (void)HAL_DMA_Abort(prev->htim->hdma[prev->dma_id]);
            }
            return;
        }
        if (ch->htim == &htim1) { mask1 |= ch->dma_flag; }
        else                    { mask3 |= ch->dma_flag; }
    }
    for (unsigned i = 0; i < BSP_DSHOT_MOTOR_COUNT; ++i)
    {
        if (g_dbg_dshot_fault) { g_dbg_dshot_last[i] = 0U; }
        else if (value != NULL) { g_dbg_dshot_last[i] = value[i]; }
    }
    g_dbg_dshot_send_count += BSP_DSHOT_MOTOR_COUNT;
    __DMB();
    __HAL_TIM_ENABLE_DMA(&htim1, mask1);
    __HAL_TIM_ENABLE_DMA(&htim3, mask3);
}

/* ========================== 对外接口 ========================== */

void BSP_DShot_Init(BSP_DShotRate_e rate)
{
    uint32_t carrier;

    BSP_DShot_Ready = 0U;
    memset(BSP_DShot_LpfPrev,  0, sizeof(BSP_DShot_LpfPrev));
    BSP_DShot_RateDowngraded = 0U;  /**< 速率降级标志（1=已降级） */

    /* ---- 1. 建立通道映射表 ---- */
    BSP_DShot_ChannelMap[BSP_PROP_LEFT_FRONT] = (BSP_DShot_Channel_t){
        &htim1, TIM_CHANNEL_1, TIM_DMA_ID_CC1, TIM_DMA_CC1, &htim1.Instance->CCR1 };
    BSP_DShot_ChannelMap[BSP_PROP_LEFT_MIDDLE] = (BSP_DShot_Channel_t){
        &htim1, TIM_CHANNEL_2, TIM_DMA_ID_CC2, TIM_DMA_CC2, &htim1.Instance->CCR2 };
    BSP_DShot_ChannelMap[BSP_PROP_LEFT_BACK] = (BSP_DShot_Channel_t){
        &htim1, TIM_CHANNEL_3, TIM_DMA_ID_CC3, TIM_DMA_CC3, &htim1.Instance->CCR3 };
    BSP_DShot_ChannelMap[BSP_PROP_RIGHT_FRONT] = (BSP_DShot_Channel_t){
        &htim1, TIM_CHANNEL_4, TIM_DMA_ID_CC4, TIM_DMA_CC4, &htim1.Instance->CCR4 };
    BSP_DShot_ChannelMap[BSP_PROP_RIGHT_MIDDLE] = (BSP_DShot_Channel_t){
        &htim3, TIM_CHANNEL_1, TIM_DMA_ID_CC1, TIM_DMA_CC1, &htim3.Instance->CCR1 };
    BSP_DShot_ChannelMap[BSP_PROP_RIGHT_BACK] = (BSP_DShot_Channel_t){
        &htim3, TIM_CHANNEL_2, TIM_DMA_ID_CC2, TIM_DMA_CC2, &htim3.Instance->CCR2 };
    BSP_DShot_ChannelMap[BSP_PROP_EIGHT_LEFT_MIDDLE] = (BSP_DShot_Channel_t){
        &htim3, TIM_CHANNEL_3, TIM_DMA_ID_CC3, TIM_DMA_CC3, &htim3.Instance->CCR3 };
    BSP_DShot_ChannelMap[BSP_PROP_EIGHT_RIGHT_MIDDLE] = (BSP_DShot_Channel_t){
        &htim3, TIM_CHANNEL_4, TIM_DMA_ID_CC4, TIM_DMA_CC4, &htim3.Instance->CCR4 };

    /* ---- 2. 选载波频率 ---- */
    switch (rate)
    {
        case BSP_DSHOT150: carrier = BSP_DSHOT_CARRIER_150; break;
        case BSP_DSHOT600: carrier = BSP_DSHOT_CARRIER_600; break;
        case BSP_DSHOT300:
        default:           carrier = BSP_DSHOT_CARRIER_300; break;
    }

    /* DSHOT600 需要 56 MHz 载波：168/56 = 3（整数，TIM1 可以），
       但 84/56 = 1.5（不是整数，TIM3 做不到）。这里检测并自动降级。 */
    if ((rate == BSP_DSHOT600) && ((BSP_DSHOT_CLK_TIM3 % carrier) != 0U))
    {
        carrier = BSP_DSHOT_CARRIER_300;  /**< 当前目标载波频率（Hz） */
        BSP_DShot_RateDowngraded = 1U;  /**< 速率降级标志（1=已降级） */
    }

    /* ---- 3. 重设预分频与自动重装值（两个定时器分别按自己的真实时钟算）----
       ARR 写 BSP_DSHOT_BIT_PERIOD（90），与 2603 的 MOTOR_BITLENGTH 一致：
       位周期 = ARR + 1 = 91 个计数。 */
    __HAL_TIM_SET_PRESCALER(&htim1, BSP_DShot_CalcPrescaler(BSP_DSHOT_CLK_TIM1, carrier));
    __HAL_TIM_SET_AUTORELOAD(&htim1, BSP_DSHOT_BIT_PERIOD);
    __HAL_TIM_SET_PRESCALER(&htim3, BSP_DShot_CalcPrescaler(BSP_DSHOT_CLK_TIM3, carrier));
    __HAL_TIM_SET_AUTORELOAD(&htim3, BSP_DSHOT_BIT_PERIOD);

    /* ---- 4. 注册 DMA 完成回调（必须在启动 PWM 之前，否则第一帧可能关不掉请求） ---- */
    for (uint8_t i = 0U; i < BSP_DSHOT_MOTOR_COUNT; i++)
    {
        DMA_HandleTypeDef *hdma = BSP_DShot_ChannelMap[i].htim->hdma[BSP_DShot_ChannelMap[i].dma_id];
        if (!hdma)
        {
            g_dbg_dshot_fault = 1U;
            return;
        }
        hdma->XferCpltCallback = BSP_DShot_DmaTcCallback;
        hdma->XferErrorCallback = BSP_DShot_DmaError;
    }

    /* ---- 5. 启动八路 PWM ----
       先把比较值写 0，保证启动瞬间输出低电平（电调不会误动作）。 */
    for (uint8_t i = 0U; i < BSP_DSHOT_MOTOR_COUNT; i++)
    {
        /* 即使初始化后第一次调用就是刷新，缓冲也必须是有效停机码。 */
        BSP_DShot_FillDmaBuf(BSP_DShot_DmaBuf[i], 0U);
        g_dbg_dshot_last[i] = 0U;
        __HAL_TIM_SET_COMPARE(BSP_DShot_ChannelMap[i].htim,
                              BSP_DShot_ChannelMap[i].channel, 0U);
    }
    /* PWM 开启前装载预分频和预装载的零比较值。 */
    htim1.Instance->EGR = TIM_EGR_UG;
    htim3.Instance->EGR = TIM_EGR_UG;
    for (unsigned i = 0; i < BSP_DSHOT_MOTOR_COUNT; ++i)
    {
        const BSP_DShot_Channel_t *ch = &BSP_DShot_ChannelMap[i];
        if (HAL_TIM_PWM_Start(ch->htim, ch->channel) != HAL_OK)
        {
            g_dbg_dshot_fault = 1U;
            return;
        }
    }
    BSP_DShot_Ready = 1U;
}

void BSP_DShot_Refresh(void)
{
    if (g_dbg_dshot_fault) BSP_DShot_StopAll();
    else BSP_DShot_Send(NULL);
}

void BSP_DShot_StopAll(void)
{
    static const uint16_t stop[BSP_DSHOT_MOTOR_COUNT] = {0};
    memset(BSP_DShot_LpfPrev, 0, sizeof(BSP_DShot_LpfPrev));
    BSP_DShot_Send(stop);
}

void BSP_DShot_Write(int16_t thrust[BSP_DSHOT_MOTOR_COUNT])
{
    float request[BSP_DSHOT_MOTOR_COUNT];
    for (unsigned i = 0; i < BSP_DSHOT_MOTOR_COUNT; i++) request[i] = (float)thrust[i];
    BSP_DShot_WriteFloat(request, thrust);
}

void BSP_DShot_WriteFloat(const float request[BSP_DSHOT_MOTOR_COUNT],
                          int16_t applied[BSP_DSHOT_MOTOR_COUNT])
{
    static const int8_t dir[BSP_DSHOT_MOTOR_COUNT] = {
        BSP_DSHOT_DIR_LEFT_FRONT,        BSP_DSHOT_DIR_LEFT_MIDDLE,
        BSP_DSHOT_DIR_LEFT_BACK,         BSP_DSHOT_DIR_RIGHT_FRONT,
        BSP_DSHOT_DIR_RIGHT_MIDDLE,      BSP_DSHOT_DIR_RIGHT_BACK,
        BSP_DSHOT_DIR_EIGHT_LEFT_MIDDLE, BSP_DSHOT_DIR_EIGHT_RIGHT_MIDDLE,
    };
    uint16_t value[BSP_DSHOT_MOTOR_COUNT];

    memset(applied, 0, sizeof(*applied) * BSP_DSHOT_MOTOR_COUNT);
    if (BSP_DShot_Ready == 0U) { return; }
    for (unsigned i = 0; i < BSP_DSHOT_MOTOR_COUNT; ++i)
        if (!isfinite(request[i])) { g_dbg_dshot_fault = 1U; break; }

    for (uint8_t i = 0U; i < BSP_DSHOT_MOTOR_COUNT; i++)
    {
        if (request[i] == 0.0f || g_dbg_dshot_fault)
        {
            BSP_DShot_LpfPrev[i] = 0.0f;
            value[i] = 0U;
            continue;
        }
        float f = request[i];

        /* 1. 单路方向系数 */
        f *= (float)dir[i];

        /* 2. 整机统一符号 */
        f *= (float)BSP_DSHOT_GLOBAL_SIGN;

        /* 3. 一阶低通：抑制启动冲击 */
        f = BSP_DSHOT_LPF_NEW_WEIGHT * f
          + (1.0f - BSP_DSHOT_LPF_NEW_WEIGHT) * (float)BSP_DShot_LpfPrev[i];

        /* 保存未量化的历史。零输入仍立即停机，不让滤波尾巴延续。 */
        if (f >  (float)BSP_DSHOT_THRUST_LIMIT) f =  (float)BSP_DSHOT_THRUST_LIMIT;
        if (f < -(float)BSP_DSHOT_THRUST_LIMIT) f = -(float)BSP_DSHOT_THRUST_LIMIT;
        BSP_DShot_LpfPrev[i] = f;
        int16_t v = fabsf(f) < BSP_DSHOT_ZERO_SNAP ? 0 : (int16_t)roundf(f);
        applied[i] = v;
        if (v == 0)     { value[i] = 0U; }
        else if (v > 0) { value[i] = (uint16_t)(BSP_DSHOT_MIN_THROTTLE + v); }
        else            { value[i] = (uint16_t)(1048 - v); }
    }
    BSP_DShot_Send(value);
}
