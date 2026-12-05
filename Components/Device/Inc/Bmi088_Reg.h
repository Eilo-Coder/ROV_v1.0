/**
  * @file    Bmi088_Reg.h
  * @brief   BMI088 寄存器地址与位定义（加速度计 + 陀螺仪）
  * @note    命名沿用本工程 Bmi088.c 的 `BMI088_ACCEL_*` / `BMI088_GYRO_*` 风格，
  *          与原工程 `BMI088reg.h` 的 `BMI088_ACC_*` 命名不同，但寄存器地址与
  *          位域完全一致（已逐项核对 Bosch BMI088 datasheet）。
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
#define BMI088_ACCEL_CHIP_ID_VALUE        0x1EU
#define BMI088_ACCEL_ERR_REG              0x02U
#define BMI088_ACCEL_STATUS               0x03U   /* bit7 = DRDY                   */
#define BMI088_ACCEL_DRDY_SHIFT           7U

/* ---- 数据输出（小端：先低字节后高字节）---- */
#define BMI088_ACCEL_XOUT_L               0x12U
#define BMI088_ACCEL_XOUT_M               0x13U
#define BMI088_ACCEL_YOUT_L               0x14U
#define BMI088_ACCEL_YOUT_M               0x15U
#define BMI088_ACCEL_ZOUT_L               0x16U
#define BMI088_ACCEL_ZOUT_M               0x17U

/* ---- 温度（11 位有符号，分辨率 0.125 ℃/LSB）---- */
#define BMI088_TEMP_M                     0x22U
#define BMI088_TEMP_L                     0x23U

/* ---- 工作配置 ---- */
#define BMI088_ACCEL_CONF                 0x40U
#define BMI088_ACCEL_CONF_MUST_Set        0x80U   /* datasheet 要求 bit7 恒为 1    */
/* 带宽（bit4~6）：OSR4 / OSR2 / NORMAL */
#define BMI088_ACCEL_BWP_SHIFT            4U
#define BMI088_ACCEL_OSR4                 (0x0U << BMI088_ACCEL_BWP_SHIFT)
#define BMI088_ACCEL_OSR2                 (0x1U << BMI088_ACCEL_BWP_SHIFT)
#define BMI088_ACCEL_NORMAL               (0x2U << BMI088_ACCEL_BWP_SHIFT)
/* 输出数据率（bit0~3） */
#define BMI088_ACCEL_ODR_SHIFT            0U
#define BMI088_ACCEL_12_5_HZ              (0x5U << BMI088_ACCEL_ODR_SHIFT)
#define BMI088_ACCEL_25_HZ                (0x6U << BMI088_ACCEL_ODR_SHIFT)
#define BMI088_ACCEL_50_HZ                (0x7U << BMI088_ACCEL_ODR_SHIFT)
#define BMI088_ACCEL_100_HZ               (0x8U << BMI088_ACCEL_ODR_SHIFT)
#define BMI088_ACCEL_200_HZ               (0x9U << BMI088_ACCEL_ODR_SHIFT)
#define BMI088_ACCEL_400_HZ               (0xAU << BMI088_ACCEL_ODR_SHIFT)
#define BMI088_ACCEL_800_HZ               (0xBU << BMI088_ACCEL_ODR_SHIFT)
#define BMI088_ACCEL_1600_HZ              (0xCU << BMI088_ACCEL_ODR_SHIFT)

/* ---- 量程 ---- */
#define BMI088_ACCEL_RANGE                0x41U
#define BMI088_ACCEL_RANGE_SHIFT          0U
#define BMI088_ACCEL_RANGE_3G             (0x0U << BMI088_ACCEL_RANGE_SHIFT)
#define BMI088_ACCEL_RANGE_6G             (0x1U << BMI088_ACCEL_RANGE_SHIFT)
#define BMI088_ACCEL_RANGE_12G            (0x2U << BMI088_ACCEL_RANGE_SHIFT)
#define BMI088_ACCEL_RANGE_24G            (0x3U << BMI088_ACCEL_RANGE_SHIFT)

/* ---- 中断引脚配置 ---- */
#define BMI088_INT1_IO_CTRL               0x53U
#define BMI088_ACCEL_INT1_IO_ENABLE_SHIFT 3U
#define BMI088_ACCEL_INT1_IO_ENABLE       (0x1U << BMI088_ACCEL_INT1_IO_ENABLE_SHIFT)
#define BMI088_ACCEL_INT1_GPIO_MODE_SHIFT 2U
#define BMI088_ACCEL_INT1_GPIO_PP         (0x0U << BMI088_ACCEL_INT1_GPIO_MODE_SHIFT)
#define BMI088_ACCEL_INT1_GPIO_OD         (0x1U << BMI088_ACCEL_INT1_GPIO_MODE_SHIFT)
#define BMI088_ACCEL_INT1_GPIO_LVL_SHIFT  1U
#define BMI088_ACCEL_INT1_GPIO_LOW        (0x0U << BMI088_ACCEL_INT1_GPIO_LVL_SHIFT)
#define BMI088_ACCEL_INT1_GPIO_HIGH       (0x1U << BMI088_ACCEL_INT1_GPIO_LVL_SHIFT)

#define BMI088_INT2_IO_CTRL               0x54U

/* ---- 中断映射 ---- */
#define BMI088_INT_MAP_DATA               0x58U
#define BMI088_ACCEL_INT2_DRDY_SHIFT      6U
#define BMI088_ACCEL_INT2_DRDY_INTERRUPT  (0x1U << BMI088_ACCEL_INT2_DRDY_SHIFT)
#define BMI088_ACCEL_INT1_DRDY_SHIFT      2U
#define BMI088_ACCEL_INT1_DRDY_INTERRUPT  (0x1U << BMI088_ACCEL_INT1_DRDY_SHIFT)

/* ---- 电源 ---- */
#define BMI088_ACCEL_PWR_CONF             0x7CU
#define BMI088_ACCEL_PWR_SUSPEND_MODE     0x03U
#define BMI088_ACCEL_PWR_ACTIVE_MODE      0x00U

#define BMI088_ACCEL_PWR_CTRL             0x7DU
#define BMI088_ACCEL_ENABLE_ACCEL_OFF     0x00U
#define BMI088_ACCEL_ENABLE_ACCEL_ON      0x04U

/* ---- 复位 ---- */
#define BMI088_ACCEL_SOFTRESET            0x7EU
#define BMI088_ACCEL_SOFTRESET_VALUE      0xB6U

/* ========================================================================== */
/* 陀螺仪（SPI 片选 PC15）                                                     */
/* ========================================================================== */

/* ---- 身份 ---- */
#define BMI088_GYRO_CHIP_ID               0x00U   /* 芯片 ID，应读到 0x0F          */
#define BMI088_GYRO_CHIP_ID_VALUE         0x0FU

/* ---- 数据输出（注意：0x01 是保留字节，所以连续读要跳过它）---- */
#define BMI088_GYRO_X_L                   0x02U
#define BMI088_GYRO_X_H                   0x03U
#define BMI088_GYRO_Y_L                   0x04U
#define BMI088_GYRO_Y_H                   0x05U
#define BMI088_GYRO_Z_L                   0x06U
#define BMI088_GYRO_Z_H                   0x07U

#define BMI088_GYRO_INT_STAT_1            0x0AU
#define BMI088_GYRO_DRDY_SHIFT            7U

/* ---- 量程 ---- */
#define BMI088_GYRO_RANGE                 0x0FU
#define BMI088_GYRO_RANGE_SHIFT           0U
#define BMI088_GYRO_2000                  (0x0U << BMI088_GYRO_RANGE_SHIFT)
#define BMI088_GYRO_1000                  (0x1U << BMI088_GYRO_RANGE_SHIFT)
#define BMI088_GYRO_500                   (0x2U << BMI088_GYRO_RANGE_SHIFT)
#define BMI088_GYRO_250                   (0x3U << BMI088_GYRO_RANGE_SHIFT)
#define BMI088_GYRO_125                   (0x4U << BMI088_GYRO_RANGE_SHIFT)

/* ---- 带宽 / 输出数据率 ---- */
#define BMI088_GYRO_BANDWIDTH             0x10U
#define BMI088_GYRO_BANDWIDTH_MUST_Set    0x80U   /* datasheet 要求 bit7 恒为 1    */
#define BMI088_GYRO_2000_532_HZ           0x00U
#define BMI088_GYRO_2000_230_HZ           0x01U
#define BMI088_GYRO_1000_116_HZ           0x02U
#define BMI088_GYRO_400_47_HZ             0x03U
#define BMI088_GYRO_200_23_HZ             0x04U
#define BMI088_GYRO_100_12_HZ             0x05U
#define BMI088_GYRO_200_64_HZ             0x06U
#define BMI088_GYRO_100_32_HZ             0x07U

/* ---- 功耗模式 ---- */
#define BMI088_GYRO_LPM1                  0x11U
#define BMI088_GYRO_NORMAL_MODE           0x00U
#define BMI088_GYRO_SUSPEND_MODE          0x80U
#define BMI088_GYRO_DEEP_SUSPEND_MODE     0x20U

/* ---- 复位 ---- */
#define BMI088_GYRO_SOFTRESET             0x14U
#define BMI088_GYRO_SOFTRESET_VALUE       0xB6U

/* ---- 数据就绪中断 ---- */
#define BMI088_GYRO_CTRL                  0x15U
#define BMI088_DRDY_OFF                   0x00U
#define BMI088_DRDY_ON                    0x80U

#define BMI088_GYRO_INT3_INT4_IO_CONF     0x16U
#define BMI088_GYRO_INT4_GPIO_MODE_SHIFT  3U
#define BMI088_GYRO_INT4_GPIO_PP          (0x0U << BMI088_GYRO_INT4_GPIO_MODE_SHIFT)
#define BMI088_GYRO_INT4_GPIO_OD          (0x1U << BMI088_GYRO_INT4_GPIO_MODE_SHIFT)
#define BMI088_GYRO_INT4_GPIO_LVL_SHIFT   2U
#define BMI088_GYRO_INT4_GPIO_LOW         (0x0U << BMI088_GYRO_INT4_GPIO_LVL_SHIFT)
#define BMI088_GYRO_INT4_GPIO_HIGH        (0x1U << BMI088_GYRO_INT4_GPIO_LVL_SHIFT)
#define BMI088_GYRO_INT3_GPIO_MODE_SHIFT  1U
#define BMI088_GYRO_INT3_GPIO_PP          (0x0U << BMI088_GYRO_INT3_GPIO_MODE_SHIFT)
#define BMI088_GYRO_INT3_GPIO_OD          (0x1U << BMI088_GYRO_INT3_GPIO_MODE_SHIFT)
#define BMI088_GYRO_INT3_GPIO_LVL_SHIFT   0U
#define BMI088_GYRO_INT3_GPIO_LOW         (0x0U << BMI088_GYRO_INT3_GPIO_LVL_SHIFT)
#define BMI088_GYRO_INT3_GPIO_HIGH        (0x1U << BMI088_GYRO_INT3_GPIO_LVL_SHIFT)

#define BMI088_GYRO_INT3_INT4_IO_MAP      0x18U
#define BMI088_GYRO_DRDY_IO_OFF           0x00U
#define BMI088_GYRO_DRDY_IO_INT3          0x01U
#define BMI088_GYRO_DRDY_IO_INT4          0x80U
#define BMI088_GYRO_DRDY_IO_BOTH          (BMI088_GYRO_DRDY_IO_INT3 | BMI088_GYRO_DRDY_IO_INT4)

/* ---- 自检 ---- */
#define BMI088_GYRO_SELF_TEST             0x3CU
#define BMI088_GYRO_RATE_OK_SHIFT         4U
#define BMI088_GYRO_RATE_OK               (0x1U << BMI088_GYRO_RATE_OK_SHIFT)
#define BMI088_GYRO_BIST_FAIL_SHIFT       2U
#define BMI088_GYRO_BIST_FAIL             (0x1U << BMI088_GYRO_BIST_FAIL_SHIFT)
#define BMI088_GYRO_BIST_RDY_SHIFT        1U
#define BMI088_GYRO_BIST_RDY              (0x1U << BMI088_GYRO_BIST_RDY_SHIFT)
#define BMI088_GYRO_TRIG_BIST_SHIFT       0U
#define BMI088_GYRO_TRIG_BIST             (0x1U << BMI088_GYRO_TRIG_BIST_SHIFT)

#endif /* DEVICE_BMI088_REG_H */
