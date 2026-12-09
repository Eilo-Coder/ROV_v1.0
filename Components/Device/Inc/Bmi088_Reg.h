/**
  * @file    Bmi088_Reg.h
  * @brief   BMI088 寄存器地址与位定义（加速度计 + 陀螺仪）
  * @note    命名统一使用 `BMI088_ACCEL_*` / `BMI088_GYRO_*` 前缀。
  *          寄存器地址与位域按 Bosch BMI088 datasheet 定义。
  *
  *          BMI088 的加速度计和陀螺仪是**两颗独立芯片**，寄存器地址空间各自从
  *          0x00 开始，所以同名地址在两个片选下含义完全不同——不要混用。
  */
#ifndef DEVICE_BMI088_REG_H
#define DEVICE_BMI088_REG_H

/* ========================================================================== */
/* 加速度计（SPI 片选 PC14）                                                   */
/* ========================================================================== */

/* ---- 身份与状态 ---- */
#define BMI088_ACCEL_CHIP_ID              0x00U   /* 芯片 ID，应读到 0x1E          */
#define BMI088_ACCEL_CHIP_ID_VALUE        0x1EU  /**< 芯片 ID 预期值 */
#define BMI088_ACCEL_ERR_REG              0x02U  /**< 错误状态寄存器地址 */
#define BMI088_ACCEL_STATUS               0x03U   /* bit7 = DRDY                   */
#define BMI088_ACCEL_DRDY_SHIFT           7U  /**< 数据就绪标志位偏移 */

/* ---- 数据输出（小端：先低字节后高字节）---- */
#define BMI088_ACCEL_XOUT_L               0x12U  /**< X 轴输出低字节寄存器地址 */
#define BMI088_ACCEL_XOUT_M               0x13U  /**< X 轴输出中字节寄存器地址 */
#define BMI088_ACCEL_YOUT_L               0x14U  /**< Y 轴输出低字节寄存器地址 */
#define BMI088_ACCEL_YOUT_M               0x15U  /**< Y 轴输出中字节寄存器地址 */
#define BMI088_ACCEL_ZOUT_L               0x16U  /**< Z 轴输出低字节寄存器地址 */
#define BMI088_ACCEL_ZOUT_M               0x17U  /**< Z 轴输出中字节寄存器地址 */

/* ---- 温度（11 位有符号，分辨率 0.125 ℃/LSB）---- */
#define BMI088_TEMP_M                     0x22U  /**< 温度数据中字节寄存器地址 */
#define BMI088_TEMP_L                     0x23U  /**< 温度数据低字节寄存器地址 */

/* ---- 工作配置 ---- */
#define BMI088_ACCEL_CONF                 0x40U  /**< 配置寄存器地址 */
#define BMI088_ACCEL_CONF_MUST_Set        0x80U   /* datasheet 要求 bit7 恒为 1    */
/* 带宽（bit4~6）：OSR4 / OSR2 / NORMAL */
#define BMI088_ACCEL_BWP_SHIFT            4U  /**< 带宽参数位偏移 */
#define BMI088_ACCEL_OSR4                 (0x0U << BMI088_ACCEL_BWP_SHIFT)  /**< 4 倍过采样配置值 */
#define BMI088_ACCEL_OSR2                 (0x1U << BMI088_ACCEL_BWP_SHIFT)  /**< 2 倍过采样配置值 */
#define BMI088_ACCEL_NORMAL               (0x2U << BMI088_ACCEL_BWP_SHIFT)  /**< 常规过采样配置值 */
/* 输出数据率（bit0~3） */
#define BMI088_ACCEL_ODR_SHIFT            0U  /**< 输出数据速率位偏移 */
#define BMI088_ACCEL_12_5_HZ              (0x5U << BMI088_ACCEL_ODR_SHIFT)  /**< 12.5 Hz 输出速率配置 */
#define BMI088_ACCEL_25_HZ                (0x6U << BMI088_ACCEL_ODR_SHIFT)  /**< 25 Hz 输出速率配置 */
#define BMI088_ACCEL_50_HZ                (0x7U << BMI088_ACCEL_ODR_SHIFT)  /**< 50 Hz 输出速率配置 */
#define BMI088_ACCEL_100_HZ               (0x8U << BMI088_ACCEL_ODR_SHIFT)  /**< 100 Hz 输出速率配置 */
#define BMI088_ACCEL_200_HZ               (0x9U << BMI088_ACCEL_ODR_SHIFT)  /**< 200 Hz 输出速率配置 */
#define BMI088_ACCEL_400_HZ               (0xAU << BMI088_ACCEL_ODR_SHIFT)  /**< 400 Hz 输出速率配置 */
#define BMI088_ACCEL_800_HZ               (0xBU << BMI088_ACCEL_ODR_SHIFT)  /**< 800 Hz 输出速率配置 */
#define BMI088_ACCEL_1600_HZ              (0xCU << BMI088_ACCEL_ODR_SHIFT)  /**< 1600 Hz 输出速率配置 */

/* ---- 量程 ---- */
#define BMI088_ACCEL_RANGE                0x41U  /**< 量程寄存器地址 */
#define BMI088_ACCEL_RANGE_SHIFT          0U  /**< 量程位偏移 */
#define BMI088_ACCEL_RANGE_3G             (0x0U << BMI088_ACCEL_RANGE_SHIFT)  /**< ±3g 量程配置值 */
#define BMI088_ACCEL_RANGE_6G             (0x1U << BMI088_ACCEL_RANGE_SHIFT)  /**< ±6g 量程配置值 */
#define BMI088_ACCEL_RANGE_12G            (0x2U << BMI088_ACCEL_RANGE_SHIFT)  /**< ±12g 量程配置值 */
#define BMI088_ACCEL_RANGE_24G            (0x3U << BMI088_ACCEL_RANGE_SHIFT)  /**< ±24g 量程配置值 */

/* ---- 中断引脚配置 ---- */
#define BMI088_INT1_IO_CTRL               0x53U  /**< INT1 引脚控制寄存器地址 */
#define BMI088_ACCEL_INT1_IO_ENABLE_SHIFT 3U  /**< INT1 输出使能位偏移 */
#define BMI088_ACCEL_INT1_IO_ENABLE       (0x1U << BMI088_ACCEL_INT1_IO_ENABLE_SHIFT)  /**< INT1 输出使能位 */
#define BMI088_ACCEL_INT1_GPIO_MODE_SHIFT 2U  /**< GPIO 输出模式位偏移 */
#define BMI088_ACCEL_INT1_GPIO_PP         (0x0U << BMI088_ACCEL_INT1_GPIO_MODE_SHIFT)  /**< 推挽输出配置值 */
#define BMI088_ACCEL_INT1_GPIO_OD         (0x1U << BMI088_ACCEL_INT1_GPIO_MODE_SHIFT)  /**< 开漏输出配置值 */
#define BMI088_ACCEL_INT1_GPIO_LVL_SHIFT  1U  /**< GPIO 电平位偏移 */
#define BMI088_ACCEL_INT1_GPIO_LOW        (0x0U << BMI088_ACCEL_INT1_GPIO_LVL_SHIFT)  /**< 低电平配置值 */
#define BMI088_ACCEL_INT1_GPIO_HIGH       (0x1U << BMI088_ACCEL_INT1_GPIO_LVL_SHIFT)  /**< 高电平配置值 */

#define BMI088_INT2_IO_CTRL               0x54U  /**< INT2 引脚控制寄存器地址 */

/* ---- 中断映射 ---- */
#define BMI088_INT_MAP_DATA               0x58U  /**< 中断映射寄存器地址 */
#define BMI088_ACCEL_INT2_DRDY_SHIFT      6U  /**< 数据就绪标志位偏移 */
#define BMI088_ACCEL_INT2_DRDY_INTERRUPT  (0x1U << BMI088_ACCEL_INT2_DRDY_SHIFT)  /**< INT2 数据就绪中断映射 */
#define BMI088_ACCEL_INT1_DRDY_SHIFT      2U  /**< 数据就绪标志位偏移 */
#define BMI088_ACCEL_INT1_DRDY_INTERRUPT  (0x1U << BMI088_ACCEL_INT1_DRDY_SHIFT)  /**< INT1 数据就绪中断映射 */

/* ---- 电源 ---- */
#define BMI088_ACCEL_PWR_CONF             0x7CU  /**< 配置寄存器地址 */
#define BMI088_ACCEL_PWR_SUSPEND_MODE     0x03U  /**< 挂起模式配置值 */
#define BMI088_ACCEL_PWR_ACTIVE_MODE      0x00U  /**< 工作模式配置值 */

#define BMI088_ACCEL_PWR_CTRL             0x7DU  /**< 电源控制寄存器地址 */
#define BMI088_ACCEL_ENABLE_ACCEL_OFF     0x00U  /**< 加速度计关闭配置值 */
#define BMI088_ACCEL_ENABLE_ACCEL_ON      0x04U  /**< 加速度计开启配置值 */

/* ---- 复位 ---- */
#define BMI088_ACCEL_SOFTRESET            0x7EU  /**< 软复位寄存器地址 */
#define BMI088_ACCEL_SOFTRESET_VALUE      0xB6U  /**< 软复位写入值 */

/* ========================================================================== */
/* 陀螺仪（SPI 片选 PC15）                                                     */
/* ========================================================================== */

/* ---- 身份 ---- */
#define BMI088_GYRO_CHIP_ID               0x00U   /* 芯片 ID，应读到 0x0F          */
#define BMI088_GYRO_CHIP_ID_VALUE         0x0FU  /**< 芯片 ID 预期值 */

/* ---- 数据输出（注意：0x01 是保留字节，所以连续读要跳过它）---- */
#define BMI088_GYRO_X_L                   0x02U  /**< X 轴低字节寄存器地址 */
#define BMI088_GYRO_X_H                   0x03U
#define BMI088_GYRO_Y_L                   0x04U  /**< Y 轴低字节寄存器地址 */
#define BMI088_GYRO_Y_H                   0x05U
#define BMI088_GYRO_Z_L                   0x06U  /**< Z 轴低字节寄存器地址 */
#define BMI088_GYRO_Z_H                   0x07U

#define BMI088_GYRO_INT_STAT_1            0x0AU  /**< 中断状态寄存器 1 地址 */
#define BMI088_GYRO_DRDY_SHIFT            7U  /**< 数据就绪标志位偏移 */

/* ---- 量程 ---- */
#define BMI088_GYRO_RANGE                 0x0FU  /**< 量程寄存器地址 */
#define BMI088_GYRO_RANGE_SHIFT           0U  /**< 量程位偏移 */
#define BMI088_GYRO_2000                  (0x0U << BMI088_GYRO_RANGE_SHIFT)  /**< ±2000 dps 量程配置值 */
#define BMI088_GYRO_1000                  (0x1U << BMI088_GYRO_RANGE_SHIFT)  /**< ±1000 dps 量程配置值 */
#define BMI088_GYRO_500                   (0x2U << BMI088_GYRO_RANGE_SHIFT)  /**< ±500 dps 量程配置值 */
#define BMI088_GYRO_250                   (0x3U << BMI088_GYRO_RANGE_SHIFT)  /**< ±250 dps 量程配置值 */
#define BMI088_GYRO_125                   (0x4U << BMI088_GYRO_RANGE_SHIFT)  /**< ±125 dps 量程配置值 */

/* ---- 带宽 / 输出数据率 ---- */
#define BMI088_GYRO_BANDWIDTH             0x10U  /**< 带宽寄存器地址 */
#define BMI088_GYRO_BANDWIDTH_MUST_Set    0x80U   /* datasheet 要求 bit7 恒为 1    */
#define BMI088_GYRO_2000_532_HZ           0x00U  /**< ±2000 dps / 532 Hz 带宽配置 */
#define BMI088_GYRO_2000_230_HZ           0x01U  /**< ±2000 dps / 230 Hz 带宽配置 */
#define BMI088_GYRO_1000_116_HZ           0x02U  /**< ±1000 dps / 116 Hz 带宽配置 */
#define BMI088_GYRO_400_47_HZ             0x03U  /**< ±400 dps / 47 Hz 带宽配置 */
#define BMI088_GYRO_200_23_HZ             0x04U  /**< ±200 dps / 23 Hz 带宽配置 */
#define BMI088_GYRO_100_12_HZ             0x05U  /**< ±100 dps / 12 Hz 带宽配置 */
#define BMI088_GYRO_200_64_HZ             0x06U  /**< ±200 dps / 64 Hz 带宽配置 */
#define BMI088_GYRO_100_32_HZ             0x07U  /**< ±100 dps / 32 Hz 带宽配置 */

/* ---- 功耗模式 ---- */
#define BMI088_GYRO_LPM1                  0x11U  /**< 低功耗模式寄存器地址 */
#define BMI088_GYRO_NORMAL_MODE           0x00U  /**< 正常模式配置值 */
#define BMI088_GYRO_SUSPEND_MODE          0x80U  /**< 挂起模式配置值 */
#define BMI088_GYRO_DEEP_SUSPEND_MODE     0x20U  /**< 挂起模式配置值 */

/* ---- 复位 ---- */
#define BMI088_GYRO_SOFTRESET             0x14U  /**< 软复位寄存器地址 */
#define BMI088_GYRO_SOFTRESET_VALUE       0xB6U  /**< 软复位写入值 */

/* ---- 数据就绪中断 ---- */
#define BMI088_GYRO_CTRL                  0x15U  /**< 控制寄存器地址 */
#define BMI088_DRDY_OFF                   0x00U  /**< 数据就绪输出关闭 */
#define BMI088_DRDY_ON                    0x80U  /**< 数据就绪输出开启 */

#define BMI088_GYRO_INT3_INT4_IO_CONF     0x16U  /**< 配置寄存器地址 */
#define BMI088_GYRO_INT4_GPIO_MODE_SHIFT  3U  /**< GPIO 输出模式位偏移 */
#define BMI088_GYRO_INT4_GPIO_PP          (0x0U << BMI088_GYRO_INT4_GPIO_MODE_SHIFT)  /**< 推挽输出配置值 */
#define BMI088_GYRO_INT4_GPIO_OD          (0x1U << BMI088_GYRO_INT4_GPIO_MODE_SHIFT)  /**< 开漏输出配置值 */
#define BMI088_GYRO_INT4_GPIO_LVL_SHIFT   2U  /**< GPIO 电平位偏移 */
#define BMI088_GYRO_INT4_GPIO_LOW         (0x0U << BMI088_GYRO_INT4_GPIO_LVL_SHIFT)  /**< 低电平配置值 */
#define BMI088_GYRO_INT4_GPIO_HIGH        (0x1U << BMI088_GYRO_INT4_GPIO_LVL_SHIFT)  /**< 高电平配置值 */
#define BMI088_GYRO_INT3_GPIO_MODE_SHIFT  1U  /**< GPIO 输出模式位偏移 */
#define BMI088_GYRO_INT3_GPIO_PP          (0x0U << BMI088_GYRO_INT3_GPIO_MODE_SHIFT)  /**< 推挽输出配置值 */
#define BMI088_GYRO_INT3_GPIO_OD          (0x1U << BMI088_GYRO_INT3_GPIO_MODE_SHIFT)  /**< 开漏输出配置值 */
#define BMI088_GYRO_INT3_GPIO_LVL_SHIFT   0U  /**< GPIO 电平位偏移 */
#define BMI088_GYRO_INT3_GPIO_LOW         (0x0U << BMI088_GYRO_INT3_GPIO_LVL_SHIFT)  /**< 低电平配置值 */
#define BMI088_GYRO_INT3_GPIO_HIGH        (0x1U << BMI088_GYRO_INT3_GPIO_LVL_SHIFT)  /**< 高电平配置值 */

#define BMI088_GYRO_INT3_INT4_IO_MAP      0x18U  /**< INT3/INT4 中断映射寄存器 */
#define BMI088_GYRO_DRDY_IO_OFF           0x00U  /**< 数据就绪不映射到引脚 */
#define BMI088_GYRO_DRDY_IO_INT3          0x01U  /**< 数据就绪映射到 INT3 */
#define BMI088_GYRO_DRDY_IO_INT4          0x80U  /**< 数据就绪映射到 INT4 */
#define BMI088_GYRO_DRDY_IO_BOTH          (BMI088_GYRO_DRDY_IO_INT3 | BMI088_GYRO_DRDY_IO_INT4)  /**< 数据就绪同时映射到 INT3 与 INT4 */

/* ---- 自检 ---- */
#define BMI088_GYRO_SELF_TEST             0x3CU  /**< 自检寄存器地址 */
#define BMI088_GYRO_RATE_OK_SHIFT         4U  /**< 速率正常标志位偏移 */
#define BMI088_GYRO_RATE_OK               (0x1U << BMI088_GYRO_RATE_OK_SHIFT)  /**< 速率正常标志 */
#define BMI088_GYRO_BIST_FAIL_SHIFT       2U  /**< 自检失败标志位偏移 */
#define BMI088_GYRO_BIST_FAIL             (0x1U << BMI088_GYRO_BIST_FAIL_SHIFT)  /**< 自检失败标志 */
#define BMI088_GYRO_BIST_RDY_SHIFT        1U  /**< 自检就绪标志位偏移 */
#define BMI088_GYRO_BIST_RDY              (0x1U << BMI088_GYRO_BIST_RDY_SHIFT)  /**< 自检就绪标志 */
#define BMI088_GYRO_TRIG_BIST_SHIFT       0U  /**< 触发自检位偏移 */
#define BMI088_GYRO_TRIG_BIST             (0x1U << BMI088_GYRO_TRIG_BIST_SHIFT)  /**< 触发自检位 */

#endif /* DEVICE_BMI088_REG_H */
