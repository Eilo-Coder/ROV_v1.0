/**
  ******************************************************************************
  * @file    MS5837.c
  * @brief   MS5837-30BA 压力/温度传感器驱动（协议 + 二阶补偿）
  * @details 驱动实现要点：
  *            - I2C 应答等待的所有分支都有明确返回值，不存在未定义返回路径；
  *            - 微秒延时使用 DWT_Delay_us，不依赖编译器优化级别的空循环；
  *            - PROM 读取 8 组数据并做 CRC4 校验，校验失败时不进入定深闭环；
  *            - dT 与温度修正全程使用有符号整数，保证负温分支计算正确；
  *            - 深度按 (P_mbar - 水面基准) * 100 / (rho * g) 换算成米。
  *          软件 I2C 的时序与事务由 BSP/bsp_soft_i2c.c 提供，本文件只发送命令并计算数据，
  *          不直接操作 GPIO。换引脚只需修改 bsp_soft_i2c.c 的 s_bus_cfg[]。
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "MS5837.h"
#include "bsp_soft_i2c.h"
#include "cmsis_os2.h"

/* ---------------- 器件常量 ---------------- */

/** 7 位从机地址（读写方向位由 BSP 层拼，不要自己左移） */
#define MS5837_I2C_ADDR7       0x76U

/** 挂在哪一路软件 I2C 上（对应 bsp_soft_i2c.c 的 s_bus_cfg[]） */
#define MS5837_SI2C_BUS        BSP_SI2C_1

#define MS5837_CMD_RESET       0x1EU  /**< 复位命令 */
#define MS5837_CMD_ADC_READ    0x00U  /**< ADC 读数命令 */
#define MS5837_CMD_PROM_BASE   0xA0U  /**< PROM 读取命令基址 */

/* OSR=1024：转换典型 2.44 ms / 最大 3.10 ms；等 4 ms 留余量，两次共 8 ms < 20 ms 任务周期 */
#define MS5837_CMD_D1          0x44U  /**< D1 压力转换命令（OSR=1024） */
#define MS5837_CMD_D2          0x54U  /**< D2 温度转换命令（OSR=1024） */
#define MS5837_CONVERT_WAIT_MS 4U

/** 复位后等 PROM 可访问的时间（ms）。 */
#define MS5837_RESET_WAIT_MS   10U

/* ---------------- 内部状态 ---------------- */
static uint16_t s_prom[8];      /* PROM word0=CRC+序列号, word1..6=校准系数 */
static bool     s_initialized;
static bool     s_surface_locked;
static float    s_surface_mbar;  /* 水面基准压力（mbar） */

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
    uint8_t  i;
    uint8_t  cmd;
    uint8_t  buf[2];

    s_initialized    = false;
    s_surface_locked = false;
    s_surface_mbar   = 0.0f;

    /* 复位。复位命令无 ACK 语义，失败会在后面 PROM CRC 处暴露。 */
    cmd = MS5837_CMD_RESET;
    (void)BSP_SI2C_SendBytes(MS5837_SI2C_BUS, MS5837_I2C_ADDR7, &cmd, 1U);
    osDelay(MS5837_RESET_WAIT_MS);

    /* 读 PROM word0..7（word0 高 4 位就是出厂 CRC） */
    for (i = 0U; i < 8U; i++)
    {
        if (!BSP_SI2C_ReadRegs(MS5837_SI2C_BUS, MS5837_I2C_ADDR7,
                               (uint8_t)(MS5837_CMD_PROM_BASE + (uint8_t)(i * 2U)),
                               buf, 2U))
        {
            return false;
        }
        s_prom[i] = (uint16_t)(((uint16_t)buf[0] << 8) | (uint16_t)buf[1]);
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

    if (!BSP_SI2C_SendBytes(MS5837_SI2C_BUS, MS5837_I2C_ADDR7, &cmd, 1U)) { return false; }
    osDelay(MS5837_CONVERT_WAIT_MS);    /* 让出 CPU，不阻塞低优先级任务 */

    if (!BSP_SI2C_ReadRegs(MS5837_SI2C_BUS, MS5837_I2C_ADDR7,
                           MS5837_CMD_ADC_READ, b, 3U))
    {
        return false;
    }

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
       dT 用 int32：低温时 dT 为负，用无符号类型会在减法处回绕。 */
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
