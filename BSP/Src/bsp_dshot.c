/**
  * @file    bsp_dshot.c
  * @brief   八路 DShot 数字电调输出实现。
  *
  * @details
  *          ┌──────────────── 为什么不用 TIM13 中断重发 ────────────────
  *          旧工程在 DshotInit() 里启动 TIM13 定时中断，靠 Dshot_IRQHandler() 周期重发
  *          当前油门值。本工程**没有采用这个方案**，原因有三：
  *            1. 新工程 TIM13 已被 CubeMX 配成 Period=3999、Prescaler=0（84 MHz 下
  *               约 21 kHz），与旧工程的时序假设不同，改它会牵动 CubeMX 生成文件；
  *            2. 旧工程在 MoveTask 初始化完成后就 `HAL_TIM_Base_Stop_IT(&htim13)`
  *               停掉了它，说明它只用于上电预热阶段，后续靠 MoveTask 每 5 ms 调一次
  *               RovDshotUpdate() 驱动 —— 也就是说**中断重发本来就是过渡方案**；
  *            3. 多一个中断就多一处与 DMA 抢占的风险。
  *          本驱动统一由 BSP_DShot_Write() 触发，调用者（move_task，5 ms 一次 = 200 Hz）
  *          远高于电调要求的最低刷新率（约 20~50 Hz），足够。
  */
#include "bsp_dshot.h"
#include "tim.h"
#include <math.h>
#include <string.h>

/* ========================== 协议时序常量 ========================== */

/**
 * DShot 位时序（与旧工程实测可用的比例一致）。
 * 一个位周期 = BSP_DSHOT_BIT_PERIOD 个定时器计数：
 *   bit0 高电平 = BIT_0 个计数（约 1/3 周期）
 *   bit1 高电平 = BIT_1 个计数（约 2/3 周期）
 * 电调靠"高电平占空比"区分 0/1，所以只要这两个比例对，绝对值可以按分频缩放。
 */
#define BSP_DSHOT_BIT_0            30U
#define BSP_DSHOT_BIT_1            60U
#define BSP_DSHOT_BIT_PERIOD       90U

/** 一帧 = 16 个数据位 + 2 个复位间隔（比较值写 0）。 */
#define BSP_DSHOT_FRAME_BITS       16U
#define BSP_DSHOT_DMA_BUF_LEN      18U

/**
 * 目标定时器计数频率（载波）。
 * 位周期 90 个计数，所以 DShot 速率 = 载波 / 90：
 *   14 MHz / 90 = 155.6 kHz (DSHOT150)
 *   28 MHz / 90 = 311.1 kHz (DSHOT300)
 *   56 MHz / 90 = 622.2 kHz (DSHOT600)
 */
#define BSP_DSHOT_CARRIER_150      14000000UL
#define BSP_DSHOT_CARRIER_300      28000000UL
#define BSP_DSHOT_CARRIER_600      56000000UL

/** 定时器输入时钟（Hz）。TIM1 挂 APB2 = 168 MHz，TIM3 挂 APB1 = 84 MHz。 */
#define BSP_DSHOT_CLK_TIM1         168000000UL
#define BSP_DSHOT_CLK_TIM3          84000000UL

/* ========================== 通道映射表 ========================== */

/**
 * @brief 推进器索引 -> (定时器句柄, 通道, DMA 索引)。
 * @note  这是"哪个电机插在哪个引脚"的唯一真相来源。换接线只改这里。
 */
typedef struct
{
    TIM_HandleTypeDef *htim;
    uint32_t           channel;
    uint32_t           dma_id;      /**< TIM_DMA_ID_CCx */
    uint32_t           dma_flag;    /**< TIM_DMA_CCx */
    volatile uint32_t *ccr;         /**< 该通道的比较寄存器地址 */
} BSP_DShot_Channel_t;

static BSP_DShot_Channel_t BSP_DShot_ChannelMap[BSP_DSHOT_MOTOR_COUNT];
static uint16_t            BSP_DShot_DmaBuf[BSP_DSHOT_MOTOR_COUNT][BSP_DSHOT_DMA_BUF_LEN];
static int16_t             BSP_DShot_LpfPrev[BSP_DSHOT_MOTOR_COUNT];
static uint8_t             BSP_DShot_Ready;

/* ========================== 运行状态 ========================== */

uint8_t BSP_DShot_RateDowngraded;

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
 *         遥测请求位本工程固定为 0（没有接收通道，发了也没人回）。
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
    data   = packet;

    for (uint8_t i = 0U; i < 3U; i++)
    {
        crc  ^= (uint16_t)(data & 0x000FU);
        data >>= 4;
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
        packet = (uint16_t)(packet << 1);
    }
    buf[16] = 0U;
    buf[17] = 0U;
}

/**
 * @brief  DMA 传输完成回调：关掉该通道的 DMA 请求。
 * @note   这一步**不能省**。不关的话定时器每产生一次比较事件都会再触发一次 DMA，
 *         波形会被重复发送成乱码（电调识别不到帧）。
 */
static void BSP_DShot_DmaTcCallback(DMA_HandleTypeDef *hdma)
{
    TIM_HandleTypeDef *htim = (TIM_HandleTypeDef *)hdma->Parent;

    if (htim == NULL) { return; }

    for (uint8_t i = 0U; i < BSP_DSHOT_MOTOR_COUNT; i++)
    {
        if ((BSP_DShot_ChannelMap[i].htim == htim) &&
            (htim->hdma[BSP_DShot_ChannelMap[i].dma_id] == hdma))
        {
            __HAL_TIM_DISABLE_DMA(htim, BSP_DShot_ChannelMap[i].dma_flag);
            return;
        }
    }
}

/** @brief 启动一路 DMA 传输。上一帧还没发完就直接放弃本次，避免打断正在进行的波形。 */
static void BSP_DShot_StartDma(uint8_t idx)
{
    const BSP_DShot_Channel_t *ch = &BSP_DShot_ChannelMap[idx];
    DMA_HandleTypeDef         *hdma = ch->htim->hdma[ch->dma_id];

    if (hdma == NULL) { return; }
    if (hdma->State != HAL_DMA_STATE_READY) { return; }

    (void)HAL_DMA_Start_IT(hdma, (uint32_t)BSP_DShot_DmaBuf[idx], (uint32_t)ch->ccr,
                           BSP_DSHOT_DMA_BUF_LEN);
    __HAL_TIM_ENABLE_DMA(ch->htim, ch->dma_flag);
}

/** @brief 直接发送八路已编码的 DShot 油门值（跳过方向/滤波/限幅）。 */
static void BSP_DShot_WriteRaw(const uint16_t value[BSP_DSHOT_MOTOR_COUNT])
{
    if (BSP_DShot_Ready == 0U) { return; }

    for (uint8_t i = 0U; i < BSP_DSHOT_MOTOR_COUNT; i++)
    {
        uint16_t v = value[i];

        if (v > BSP_DSHOT_MAX_THROTTLE) { v = BSP_DSHOT_MAX_THROTTLE; }
        if (v < BSP_DSHOT_MIN_THROTTLE) { v = BSP_DSHOT_MIN_THROTTLE; }

        BSP_DShot_FillDmaBuf(BSP_DShot_DmaBuf[i], v);
        BSP_DShot_StartDma(i);
    }
}

/* ========================== 对外接口 ========================== */

void BSP_DShot_Init(BSP_DShotRate_e rate)
{
    uint32_t carrier;

    memset(BSP_DShot_LpfPrev,  0, sizeof(BSP_DShot_LpfPrev));
    BSP_DShot_RateDowngraded = 0U;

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
        carrier = BSP_DSHOT_CARRIER_300;
        BSP_DShot_RateDowngraded = 1U;
    }

    /* ---- 3. 重设预分频与自动重装值（两个定时器分别按自己的真实时钟算）---- */
    __HAL_TIM_SET_PRESCALER(&htim1, BSP_DShot_CalcPrescaler(BSP_DSHOT_CLK_TIM1, carrier));
    __HAL_TIM_SET_AUTORELOAD(&htim1, BSP_DSHOT_BIT_PERIOD - 1U);
    __HAL_TIM_SET_PRESCALER(&htim3, BSP_DShot_CalcPrescaler(BSP_DSHOT_CLK_TIM3, carrier));
    __HAL_TIM_SET_AUTORELOAD(&htim3, BSP_DSHOT_BIT_PERIOD - 1U);

    /* ---- 4. 注册 DMA 完成回调（必须在启动 PWM 之前，否则第一帧可能关不掉请求） ---- */
    for (uint8_t i = 0U; i < BSP_DSHOT_MOTOR_COUNT; i++)
    {
        DMA_HandleTypeDef *hdma = BSP_DShot_ChannelMap[i].htim->hdma[BSP_DShot_ChannelMap[i].dma_id];
        if (hdma != NULL)
        {
            hdma->XferCpltCallback = BSP_DShot_DmaTcCallback;
        }
    }

    /* ---- 5. 启动八路 PWM ----
       先把比较值写 0，保证启动瞬间输出低电平（电调不会误动作）。 */
    for (uint8_t i = 0U; i < BSP_DSHOT_MOTOR_COUNT; i++)
    {
        __HAL_TIM_SET_COMPARE(BSP_DShot_ChannelMap[i].htim,
                              BSP_DShot_ChannelMap[i].channel, 0U);
    }
    for (uint8_t i = 0U; i < BSP_DSHOT_MOTOR_COUNT; i++)
    {
        (void)HAL_TIM_PWM_Start(BSP_DShot_ChannelMap[i].htim,
                                BSP_DShot_ChannelMap[i].channel);
    }

    BSP_DShot_Ready = 1U;
}

void BSP_DShot_Write(int16_t thrust[BSP_DSHOT_MOTOR_COUNT])
{
    static const int8_t dir[BSP_DSHOT_MOTOR_COUNT] = {
        BSP_DSHOT_DIR_LEFT_FRONT,        BSP_DSHOT_DIR_LEFT_MIDDLE,
        BSP_DSHOT_DIR_LEFT_BACK,         BSP_DSHOT_DIR_RIGHT_FRONT,
        BSP_DSHOT_DIR_RIGHT_MIDDLE,      BSP_DSHOT_DIR_RIGHT_BACK,
        BSP_DSHOT_DIR_EIGHT_LEFT_MIDDLE, BSP_DSHOT_DIR_EIGHT_RIGHT_MIDDLE,
    };
    uint16_t value[BSP_DSHOT_MOTOR_COUNT];

    if (BSP_DShot_Ready == 0U) { return; }

    for (uint8_t i = 0U; i < BSP_DSHOT_MOTOR_COUNT; i++)
    {
        float f = (float)thrust[i];

        /* 1. 单路方向系数 */
        f *= (float)dir[i];

        /* 2. 整机统一符号 */
        f *= (float)BSP_DSHOT_GLOBAL_SIGN;

        /* 3. 一阶低通：抑制启动冲击 */
        f = BSP_DSHOT_LPF_NEW_WEIGHT * f
          + (1.0f - BSP_DSHOT_LPF_NEW_WEIGHT) * (float)BSP_DShot_LpfPrev[i];

        /* 4. 低速清零：绝对值太小直接归零，避免电机在零位嗡嗡响 */
        if (fabsf(f) < BSP_DSHOT_ZERO_SNAP)
        {
            f = 0.0f;
        }

        /* 5. 限幅到 ±999（留出 DShot 油门编码的有效范围） */
        if (f >  (float)BSP_DSHOT_THRUST_LIMIT) { f =  (float)BSP_DSHOT_THRUST_LIMIT; }
        if (f < -(float)BSP_DSHOT_THRUST_LIMIT) { f = -(float)BSP_DSHOT_THRUST_LIMIT; }

        BSP_DShot_LpfPrev[i] = (int16_t)f;
        thrust[i]            = (int16_t)f;

        /* 6. 映射到 DShot 油门编码：
              非负 -> 48 + v（48 ~ 1047）
              负   -> 1048 - v（1048 ~ 2047）
              0 恒落在 48（最小有效油门），不会落到电调不认的 0 编码。 */
        if (f >= 0.0f)
        {
            value[i] = (uint16_t)(BSP_DSHOT_MIN_THROTTLE + (uint16_t)f);
        }
        else
        {
            value[i] = (uint16_t)(1048U - (uint16_t)(-f));
        }
    }

    BSP_DShot_WriteRaw(value);
}

void BSP_DShot_StopAll(void)
{
    uint16_t value[BSP_DSHOT_MOTOR_COUNT];

    /* 清空低通历史，否则停转后滤波尾巴会继续拖着小转速 */
    memset(BSP_DShot_LpfPrev, 0, sizeof(BSP_DShot_LpfPrev));

    for (uint8_t i = 0U; i < BSP_DSHOT_MOTOR_COUNT; i++)
    {
        value[i] = BSP_DSHOT_MIN_THROTTLE;
    }
    BSP_DShot_WriteRaw(value);
}
