/**
  ******************************************************************************
  * @file    bsp_soft_i2c.c
  * @brief   通用软件 I2C 总线层实现（位翻转 + 帧级事务）。
  * @details 移植到其他工程时只需要改两处：
  *            1) s_bus_cfg[] 里的引脚（按你的板子改 GPIOx / GPIO_PIN_n）
  *            2) 若延时函数不叫 DWT_Delay_us，改 BSP_SI2C_DELAY_US 宏
  *          其余代码（时序、事务、ACK 处理）不用动。
  ******************************************************************************
  */

#include "bsp_soft_i2c.h"
#include "bsp_dwt.h"
#include "main.h"      /* GPIOx / GPIO_PIN_n 定义来自 CubeMX 生成的 gpio.h */

/**
  * @brief  微秒延时入口。换工程时如果延时函数名不同，只改这一行。
  */
#define BSP_SI2C_DELAY_US(us)   DWT_Delay_us(us)

/**
  * @brief  总线配置表。新增一路软件 I2C 就在这里加一行，设备层代码不用改。
  * @note   half_period_us：SCL 半周期延时。2 μs 对应约 240 kHz（MS5837 上限 400 kHz，
  *         厂商建议 60~100 kHz，想更保守可改 5）。ack_timeout：等待 ACK 的轮询次数，
  *         每次间隔 1 μs，正常 ACK 只需几微秒，50 次已有十倍余量；
  *         器件掉线时单次事务最坏忙等 = ack_timeout × 1 μs，不会长时间卡死任务。
  */
typedef struct
{
    GPIO_TypeDef *scl_port;
    uint16_t      scl_pin;  /**< SCL 引脚掩码 */
    GPIO_TypeDef *sda_port;
    uint16_t      sda_pin;  /**< SDA 引脚掩码 */
    uint8_t       half_period_us;  /**< 半周期延时（us） */
    uint16_t      ack_timeout;  /**< 应答等待超时次数 */
} BSP_SI2C_BusCfg_t;

static const BSP_SI2C_BusCfg_t s_bus_cfg[BSP_SI2C_BUS_COUNT] =
{
    /* BSP_SI2C_1：PB10=SCL / PB11=SDA，MS5837 压力传感器 */
    [BSP_SI2C_1] = { GPIOB, GPIO_PIN_10, GPIOB, GPIO_PIN_11, 2U, 50U },
};

/* ---------------- 引脚原语（内部） ---------------- */

static inline void SclSet(const BSP_SI2C_BusCfg_t *c) { HAL_GPIO_WritePin(c->scl_port, c->scl_pin, GPIO_PIN_SET);   }
static inline void SclClr(const BSP_SI2C_BusCfg_t *c) { HAL_GPIO_WritePin(c->scl_port, c->scl_pin, GPIO_PIN_RESET); }
static inline void SdaSet(const BSP_SI2C_BusCfg_t *c) { HAL_GPIO_WritePin(c->sda_port, c->sda_pin, GPIO_PIN_SET);   }
static inline void SdaClr(const BSP_SI2C_BusCfg_t *c) { HAL_GPIO_WritePin(c->sda_port, c->sda_pin, GPIO_PIN_RESET); }
static inline bool SdaIsLow(const BSP_SI2C_BusCfg_t *c) { return HAL_GPIO_ReadPin(c->sda_port, c->sda_pin) == GPIO_PIN_RESET; }

/** @brief 取总线配置；编号越界时返回 NULL（调用方必须判空） */
static const BSP_SI2C_BusCfg_t *CfgOf(BSP_SI2C_Bus_e bus)
{
    if ((uint32_t)bus >= (uint32_t)BSP_SI2C_BUS_COUNT) { return NULL; }
    return &s_bus_cfg[bus];
}

static void Start(const BSP_SI2C_BusCfg_t *c)
{
    SdaSet(c);
    SclSet(c);
    BSP_SI2C_DELAY_US(c->half_period_us);
    SdaClr(c);                       /* SCL 高电平期间 SDA 下降沿 = START */
    BSP_SI2C_DELAY_US(c->half_period_us);
    SclClr(c);
}

static void Stop(const BSP_SI2C_BusCfg_t *c)
{
    SclClr(c);
    SdaClr(c);
    BSP_SI2C_DELAY_US(c->half_period_us);
    SclSet(c);
    BSP_SI2C_DELAY_US(c->half_period_us);
    SdaSet(c);                       /* SCL 高电平期间 SDA 上升沿 = STOP，释放总线 */
}

/** @retval true = 收到 ACK；false = 超时（已自动发 STOP 释放总线） */
static bool WaitAck(const BSP_SI2C_BusCfg_t *c)
{
    uint16_t timeout = c->ack_timeout;

    SdaSet(c);                       /* 释放 SDA，交给从机拉低 */
    BSP_SI2C_DELAY_US(c->half_period_us);
    SclSet(c);
    BSP_SI2C_DELAY_US(c->half_period_us);

    while (!SdaIsLow(c))
    {
        if (--timeout == 0U)
        {
            SclClr(c);
            Stop(c);
            return false;
        }
        BSP_SI2C_DELAY_US(1);
    }

    SclClr(c);
    return true;
}

static void SendByteRaw(const BSP_SI2C_BusCfg_t *c, uint8_t dat)
{
    uint8_t i;  /**< 循环索引 */

    for (i = 0U; i < 8U; i++)
    {
        SclClr(c);
        if ((dat & 0x80U) != 0U) { SdaSet(c); }
        else                     { SdaClr(c); }
        BSP_SI2C_DELAY_US(c->half_period_us);
        SclSet(c);
        BSP_SI2C_DELAY_US(c->half_period_us);
        dat <<= 1;
    }
    SclClr(c);
}

static uint8_t ReadByteRaw(const BSP_SI2C_BusCfg_t *c, bool ack)
{
    uint8_t i;  /**< 循环索引 */
    uint8_t value = 0U;

    SdaSet(c);                       /* 释放总线，准备采样从机输出 */
    for (i = 0U; i < 8U; i++)
    {
        SclClr(c);
        BSP_SI2C_DELAY_US(c->half_period_us);
        SclSet(c);
        value <<= 1;
        if (!SdaIsLow(c)) { value |= 1U; }
        BSP_SI2C_DELAY_US(c->half_period_us);
    }
    SclClr(c);

    if (ack) { SdaClr(c); }          /* ACK = 拉低 SDA */
    else     { SdaSet(c); }          /* NACK = 释放 SDA */
    BSP_SI2C_DELAY_US(c->half_period_us);
    SclSet(c);
    BSP_SI2C_DELAY_US(c->half_period_us);
    SclClr(c);
    SdaSet(c);                       /* 恢复空闲 */

    return value;
}

/** @brief 拼 8 位地址字节：7 位地址 << 1 | 读写方向 */
static inline uint8_t AddrByte(uint8_t addr7, bool read)
{
    return (uint8_t)(((addr7 & 0x7FU) << 1) | (read ? 1U : 0U));
}

/* ---------------- 对外接口 ---------------- */

void BSP_SI2C_Init(void)
{
    uint32_t i;  /**< 循环索引 */

    for (i = 0U; i < (uint32_t)BSP_SI2C_BUS_COUNT; i++)
    {
        BSP_SI2C_BusRecover((BSP_SI2C_Bus_e)i);
    }
}

void BSP_SI2C_BusRecover(BSP_SI2C_Bus_e bus)
{
    const BSP_SI2C_BusCfg_t *c = CfgOf(bus);
    uint8_t i;  /**< 循环索引 */

    if (c == NULL) { return; }

    SdaSet(c);
    SclSet(c);
    BSP_SI2C_DELAY_US(c->half_period_us);

    /* 9 个时钟把从机移位寄存器里的残留数据吐完，SDA 被拉死时也能放开 */
    for (i = 0U; i < 9U; i++)
    {
        SclClr(c);
        BSP_SI2C_DELAY_US(c->half_period_us);
        SclSet(c);
        BSP_SI2C_DELAY_US(c->half_period_us);
    }

    Stop(c);
}

bool BSP_SI2C_Probe(BSP_SI2C_Bus_e bus, uint8_t addr7)
{
    const BSP_SI2C_BusCfg_t *c = CfgOf(bus);

    if (c == NULL) { return false; }

    Start(c);
    SendByteRaw(c, AddrByte(addr7, false));
    if (!WaitAck(c))
    {
        return false;                /* WaitAck 内部已发 STOP */
    }
    Stop(c);
    return true;
}

bool BSP_SI2C_SendBytes(BSP_SI2C_Bus_e bus, uint8_t addr7,
                        const uint8_t *data, uint16_t len)
{
    const BSP_SI2C_BusCfg_t *c = CfgOf(bus);
    uint16_t i;  /**< 循环索引 */

    if (c == NULL) { return false; }
    if ((len > 0U) && (data == NULL)) { return false; }

    Start(c);
    SendByteRaw(c, AddrByte(addr7, false));
    if (!WaitAck(c)) { return false; }

    for (i = 0U; i < len; i++)
    {
        SendByteRaw(c, data[i]);
        if (!WaitAck(c)) { return false; }
    }

    Stop(c);
    return true;
}

bool BSP_SI2C_ReceiveBytes(BSP_SI2C_Bus_e bus, uint8_t addr7,
                           uint8_t *buf, uint16_t len)
{
    const BSP_SI2C_BusCfg_t *c = CfgOf(bus);
    uint16_t i;  /**< 循环索引 */

    if ((c == NULL) || (buf == NULL) || (len == 0U)) { return false; }

    Start(c);
    SendByteRaw(c, AddrByte(addr7, true));
    if (!WaitAck(c)) { return false; }

    for (i = 0U; i < len; i++)
    {
        buf[i] = ReadByteRaw(c, (i + 1U) < len);   /* 最后一字节回 NACK */
    }

    Stop(c);
    return true;
}

bool BSP_SI2C_WriteRegs(BSP_SI2C_Bus_e bus, uint8_t addr7, uint8_t cmd,
                        const uint8_t *data, uint16_t len)
{
    const BSP_SI2C_BusCfg_t *c = CfgOf(bus);
    uint16_t i;  /**< 循环索引 */

    if (c == NULL) { return false; }
    if ((len > 0U) && (data == NULL)) { return false; }

    Start(c);
    SendByteRaw(c, AddrByte(addr7, false));
    if (!WaitAck(c)) { return false; }

    SendByteRaw(c, cmd);
    if (!WaitAck(c)) { return false; }

    for (i = 0U; i < len; i++)
    {
        SendByteRaw(c, data[i]);
        if (!WaitAck(c)) { return false; }
    }

    Stop(c);
    return true;
}

bool BSP_SI2C_ReadRegs(BSP_SI2C_Bus_e bus, uint8_t addr7, uint8_t cmd,
                       uint8_t *buf, uint16_t len)
{
    const BSP_SI2C_BusCfg_t *c = CfgOf(bus);
    uint16_t i;  /**< 循环索引 */

    if ((c == NULL) || (buf == NULL) || (len == 0U)) { return false; }

    /* 第一次：写命令 */
    Start(c);
    SendByteRaw(c, AddrByte(addr7, false));
    if (!WaitAck(c)) { return false; }
    SendByteRaw(c, cmd);
    if (!WaitAck(c)) { return false; }
    Stop(c);

    /* 第二次：重新起始读数据 */
    Start(c);
    SendByteRaw(c, AddrByte(addr7, true));
    if (!WaitAck(c)) { return false; }

    for (i = 0U; i < len; i++)
    {
        buf[i] = ReadByteRaw(c, (i + 1U) < len);
    }

    Stop(c);
    return true;
}

/* ---------------- 低层逃生口 ---------------- */

void BSP_SI2C_Start(BSP_SI2C_Bus_e bus)
{
    const BSP_SI2C_BusCfg_t *c = CfgOf(bus);
    if (c != NULL) { Start(c); }
}

void BSP_SI2C_Stop(BSP_SI2C_Bus_e bus)
{
    const BSP_SI2C_BusCfg_t *c = CfgOf(bus);
    if (c != NULL) { Stop(c); }
}

bool BSP_SI2C_SendByte(BSP_SI2C_Bus_e bus, uint8_t data)
{
    const BSP_SI2C_BusCfg_t *c = CfgOf(bus);
    if (c == NULL) { return false; }
    SendByteRaw(c, data);
    return WaitAck(c);
}

uint8_t BSP_SI2C_ReadByte(BSP_SI2C_Bus_e bus, bool ack)
{
    const BSP_SI2C_BusCfg_t *c = CfgOf(bus);
    if (c == NULL) { return 0U; }
    return ReadByteRaw(c, ack);
}
