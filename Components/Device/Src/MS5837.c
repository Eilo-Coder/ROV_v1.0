/**
  ******************************************************************************
  * @file    MS5837.c
  * @brief   MS5837-30BA 压力/温度传感器驱动（软件 I2C + 二阶补偿）
  * @details 相比旧工程的修正：
  *            1. WaitAck 成功路径补 return（旧版漏写，返回值是未定义行为）
  *            2. 微秒延时用 DWT_Delay_us（旧版是依赖优化级别的空循环）
  *            3. PROM 读 7 组并做 CRC4 校验，读错不进闭环
  *            4. dT/温度修正全用有符号 int，消除负温分支的无符号减法错误
  *            5. 深度按 (P_mbar - 水面基准) * 100 / (rho*g) 换算成**米**
  *               （旧版只做 P/10 相减，得到的其实是 mbar 差值，1 m 水深会读成 ~98）
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "MS5837.h"
#include "main.h"
#include "bsp_dwt.h"
#include "cmsis_os2.h"

/* ---------------- 软件 I2C 引脚（CubeMX 已配 SCL=PP / SDA=OD） ---------------- */
#define MS5837_SCL_SET()   HAL_GPIO_WritePin(MS5837_SCL_GPIO_Port, MS5837_SCL_Pin, GPIO_PIN_SET)
#define MS5837_SCL_CLR()   HAL_GPIO_WritePin(MS5837_SCL_GPIO_Port, MS5837_SCL_Pin, GPIO_PIN_RESET)
/* SDA 是开漏：写 1 即释放总线，此时读 IDR 得到的就是总线电平，无需切 GPIO 方向 */
#define MS5837_SDA_SET()   HAL_GPIO_WritePin(MS5837_SDA_GPIO_Port, MS5837_SDA_Pin, GPIO_PIN_SET)
#define MS5837_SDA_CLR()   HAL_GPIO_WritePin(MS5837_SDA_GPIO_Port, MS5837_SDA_Pin, GPIO_PIN_RESET)
#define MS5837_SDA_READ()  HAL_GPIO_ReadPin(MS5837_SDA_GPIO_Port, MS5837_SDA_Pin)

/* ---------------- MS5837 命令（30BA，7 位地址 0x76） ---------------- */
#define MS5837_I2C_ADDR_W     0xECU   /* 0x76 << 1 */
#define MS5837_I2C_ADDR_R     0xEDU   /* (0x76 << 1) | 1 */
#define MS5837_CMD_RESET      0x1EU
#define MS5837_CMD_ADC_READ   0x00U
#define MS5837_CMD_PROM_BASE  0xA0U

/* OSR=1024：转换典型 2.44 ms / 最大 3.10 ms；等 4 ms 留余量，两次共 8 ms < 20 ms 任务周期 */
#define MS5837_CMD_D1         0x44U
#define MS5837_CMD_D2         0x54U
#define MS5837_CONVERT_WAIT_MS 4U

/** ACK 等待上限（次）。传感器不在线时能有限退出，不永久卡死任务。 */
#define MS5837_ACK_TIMEOUT    200U

/* ---------------- 内部状态 ---------------- */
static uint16_t s_prom[8];      /* PROM word0=CRC+序列号, word1..6=校准系数 */
static bool     s_initialized;
static bool     s_surface_locked;
static float    s_surface_mbar;  /* 水面基准压力（mbar） */

/* ---------------- 软件 I2C 原语 ---------------- */

static void MS5837_I2cStart(void)
{
    MS5837_SDA_SET();
    MS5837_SCL_SET();
    DWT_Delay_us(2);
    MS5837_SDA_CLR();
    DWT_Delay_us(2);
    MS5837_SCL_CLR();
}

static void MS5837_I2cStop(void)
{
    MS5837_SCL_CLR();
    MS5837_SDA_CLR();
    DWT_Delay_us(2);
    MS5837_SCL_SET();
    DWT_Delay_us(2);
    MS5837_SDA_SET();   /* 释放总线 */
}

/** @return true = 收到 ACK；false = 超时（传感器未连接/总线异常） */
static bool MS5837_I2cWaitAck(void)
{
    uint16_t timeout = MS5837_ACK_TIMEOUT;

    MS5837_SDA_SET();       /* 释放 SDA，交给从机拉低 */
    DWT_Delay_us(2);
    MS5837_SCL_SET();
    DWT_Delay_us(2);

    while (MS5837_SDA_READ() != GPIO_PIN_RESET)
    {
        if (--timeout == 0U)
        {
            MS5837_I2cStop();
            return false;
        }
        DWT_Delay_us(1);
    }

    MS5837_SCL_CLR();
    return true;
}

static void MS5837_I2cSendByte(uint8_t dat)
{
    uint8_t i;

    for (i = 0U; i < 8U; i++)
    {
        MS5837_SCL_CLR();
        if ((dat & 0x80U) != 0U) { MS5837_SDA_SET(); }
        else                     { MS5837_SDA_CLR(); }
        DWT_Delay_us(2);
        MS5837_SCL_SET();
        DWT_Delay_us(2);
        dat <<= 1;
    }
    MS5837_SCL_CLR();
}

/**
 * @brief 读一个字节并发送 ACK/NACK。
 * @param ack true=读完发 ACK（继续读）；false=发 NACK（本次读完）
 */
static uint8_t MS5837_I2cReadByte(bool ack)
{
    uint8_t i;
    uint8_t value = 0U;

    MS5837_SDA_SET();       /* 释放总线，准备采样从机输出 */
    for (i = 0U; i < 8U; i++)
    {
        MS5837_SCL_CLR();
        DWT_Delay_us(2);
        MS5837_SCL_SET();
        value <<= 1;
        if (MS5837_SDA_READ() != GPIO_PIN_RESET) { value |= 1U; }
        DWT_Delay_us(2);
    }
    MS5837_SCL_CLR();

    if (ack) { MS5837_SDA_CLR(); }  /* ACK = 拉低 SDA */
    else     { MS5837_SDA_SET(); }  /* NACK = 释放 SDA */
    DWT_Delay_us(2);
    MS5837_SCL_SET();
    DWT_Delay_us(2);
    MS5837_SCL_CLR();
    MS5837_SDA_SET();               /* 恢复空闲 */

    return value;
}

/** 写一个寄存器（命令）字节，带 ACK 检查 */
static bool MS5837_WriteCmd(uint8_t cmd)
{
    MS5837_I2cStart();
    MS5837_I2cSendByte(MS5837_I2C_ADDR_W);
    if (!MS5837_I2cWaitAck()) { return false; }
    MS5837_I2cSendByte(cmd);
    if (!MS5837_I2cWaitAck()) { return false; }
    MS5837_I2cStop();
    return true;
}

/* ---------------- PROM CRC4（datasheet / BlueRobotics 参考实现） ---------------- */

static uint8_t MS5837_Crc4(const uint16_t *prom)
{
    uint16_t n_rem = 0U;
    uint16_t n_prom[8];
    uint8_t  i;
    uint8_t  bit;

    for (i = 0U; i < 8U; i++) { n_prom[i] = prom[i]; }
    n_prom[0] &= 0x0FFFU;   /* CRC 高 4 位清掉再算 */
    n_prom[7] = 0U;

    for (i = 0U; i < 16U; i++)
    {
        if ((i & 1U) != 0U) { n_rem ^= (n_prom[i >> 1] & 0x00FFU); }
        else                { n_rem ^= (n_prom[i >> 1] >> 8); }

        for (bit = 8U; bit > 0U; bit--)
        {
            if ((n_rem & 0x8000U) != 0U) { n_rem = (uint16_t)((n_rem << 1) ^ 0x3000U); }
            else                         { n_rem = (uint16_t)(n_rem << 1); }
        }
    }
    return (uint8_t)((n_rem >> 12) & 0x000FU);
}

/* ---------------- 对外接口 ---------------- */

bool MS5837_Init(void)
{
    uint8_t i;

    s_initialized    = false;
    s_surface_locked = false;
    s_surface_mbar   = 0.0f;

    /* 复位。复位命令无 ACK 语义，不检查返回值；失败会在后面 PROM CRC 处暴露。 */
    (void)MS5837_WriteCmd(MS5837_CMD_RESET);
    osDelay(10);    /* datasheet: 复位后需等待 PROM 可访问 */

    /* 读 PROM word0..7（word0 高 4 位就是出厂 CRC） */
    for (i = 0U; i < 8U; i++)
    {
        MS5837_I2cStart();
        MS5837_I2cSendByte(MS5837_I2C_ADDR_W);
        if (!MS5837_I2cWaitAck()) { return false; }
        MS5837_I2cSendByte((uint8_t)(MS5837_CMD_PROM_BASE + (uint8_t)(i * 2U)));
        if (!MS5837_I2cWaitAck()) { return false; }
        MS5837_I2cStop();

        MS5837_I2cStart();
        MS5837_I2cSendByte(MS5837_I2C_ADDR_R);
        if (!MS5837_I2cWaitAck()) { return false; }
        s_prom[i] = (uint16_t)(((uint16_t)MS5837_I2cReadByte(true) << 8) |
                               (uint16_t)MS5837_I2cReadByte(false));
        MS5837_I2cStop();
    }

    /* CRC 不过说明 PROM 读错了（I2C 噪声 / 传感器没接），不能拿去算深度 */
    if (MS5837_Crc4(s_prom) != (uint8_t)(s_prom[0] >> 12)) { return false; }

    /* 系数全 0 / 全 1 也是无效 PROM */
    for (i = 1U; i <= 6U; i++)
    {
        if ((s_prom[i] == 0U) || (s_prom[i] == 0xFFFFU)) { return false; }
    }

    s_initialized = true;
    return true;
}

/** 启动一次 ADC 转换并读取 24 位结果。 */
static bool MS5837_ReadAdc(uint8_t cmd, uint32_t *out)
{
    uint8_t b[3];

    if (!MS5837_WriteCmd(cmd)) { return false; }
    osDelay(MS5837_CONVERT_WAIT_MS);    /* 让出 CPU，不阻塞低优先级任务 */

    MS5837_I2cStart();
    MS5837_I2cSendByte(MS5837_I2C_ADDR_W);
    if (!MS5837_I2cWaitAck()) { return false; }
    MS5837_I2cSendByte(MS5837_CMD_ADC_READ);
    if (!MS5837_I2cWaitAck()) { return false; }
    MS5837_I2cStop();

    MS5837_I2cStart();
    MS5837_I2cSendByte(MS5837_I2C_ADDR_R);
    if (!MS5837_I2cWaitAck()) { return false; }
    b[0] = MS5837_I2cReadByte(true);
    b[1] = MS5837_I2cReadByte(true);
    b[2] = MS5837_I2cReadByte(false);
    MS5837_I2cStop();

    *out = ((uint32_t)b[0] << 16) | ((uint32_t)b[1] << 8) | (uint32_t)b[2];
    return true;
}

bool MS5837_Read(MS5837_Data_t *data)
{
    uint32_t d1;
    uint32_t d2;
    int32_t  dT;
    int64_t  temp;
    int64_t  off;
    int64_t  sens;
    int64_t  temp2;
    int64_t  off2;
    int64_t  sens2;
    int64_t  p_raw;
    float    pressure_mbar;
    float    delta_mbar;
    float    temp_c;

    if ((data == NULL) || (!s_initialized)) { return false; }

    if (!MS5837_ReadAdc(MS5837_CMD_D1, &d1)) { return false; }
    if (!MS5837_ReadAdc(MS5837_CMD_D2, &d2)) { return false; }

    /* ---- 一阶补偿（30BA）----
       dT = D2 - C5*2^8；TEMP = 2000 + dT*C6/2^23
       OFF = C2*2^16 + C4*dT/2^7；SENS = C1*2^15 + C3*dT/2^8
       dT 用 int32：低温时 dT 为负，旧工程用 uint64 会在减法处回绕。 */
    dT   = (int32_t)d2 - (int32_t)s_prom[5] * 256;
    temp = 2000 + ((int64_t)dT * (int64_t)s_prom[6]) / 8388608LL;
    off  = (int64_t)s_prom[2] * 65536LL + ((int64_t)s_prom[4] * (int64_t)dT) / 128LL;
    sens = (int64_t)s_prom[1] * 32768LL + ((int64_t)s_prom[3] * (int64_t)dT) / 256LL;

    /* ---- 二阶温度补偿（30BA，TEMP 单位 0.01℃）---- */
    temp2 = 0;
    off2  = 0;
    sens2 = 0;
    if (temp < 2000LL)
    {
        int64_t t2 = temp - 2000LL;
        temp2 = 3LL * (int64_t)dT * (int64_t)dT / 8589934592LL;   /* 2^33 */
        off2  = 3LL * t2 * t2 / 2LL;
        sens2 = 5LL * t2 * t2 / 8LL;
        if (temp < -1500LL)     /* 低于 -15℃ */
        {
            int64_t t3 = temp + 1500LL;
            off2  += 7LL * t3 * t3;
            sens2 += 4LL * t3 * t3;
        }
    }
    else
    {
        int64_t t2 = temp - 2000LL;
        temp2 = 2LL * (int64_t)dT * (int64_t)dT / 137438953472LL; /* 2^37 */
        off2  = t2 * t2 / 16LL;
        sens2 = 0;
    }

    temp -= temp2;
    off  -= off2;
    sens -= sens2;

    /* P 原始值 /10 = mbar（30BA 标度） */
    p_raw = (((int64_t)d1 * sens) / 2097152LL - off) / 8192LL;
    pressure_mbar = (float)p_raw / 10.0f;
    temp_c        = (float)temp / 100.0f;

    /* 合理性检查：30BA 量程 0~30 bar = 0~30000 mbar，温度 -20~85℃ */
    if ((pressure_mbar < 0.0f) || (pressure_mbar > 30000.0f) ||
        (temp_c < -30.0f) || (temp_c > 100.0f))
    {
        return false;
    }

    /* 水面基准：第一次有效采样锁定。上电时必须在空气中。 */
    if (!s_surface_locked)
    {
        s_surface_mbar   = pressure_mbar;
        s_surface_locked = true;
    }

    delta_mbar = pressure_mbar - s_surface_mbar;

    data->pressure_mbar = pressure_mbar;
    data->temp          = (int32_t)(temp_c * 100.0f + 0.5f);   /* 0.01℃ 整数 */
    /* mbar → Pa 乘 100；Pa/(rho*g) 得米 */
    data->depth_m       = delta_mbar * 100.0f /
                          (MS5837_WATER_DENSITY * MS5837_GRAVITY);
    return true;
}
