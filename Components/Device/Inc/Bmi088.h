/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : Bmi088.h
  * @brief          : BMI088 六轴 IMU 模块（加速度计 + 陀螺仪）
  ******************************************************************************
  * @attention      : SPI 接口，默认量程 ±6G / ±2000dps
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef DEVICE_BMI088_H
#define DEVICE_BMI088_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "Bmi088_Reg.h"
#include "stdint.h"
#include "stdbool.h"

/* Defines ------------------------------------------------------------------*/

#define BMI088_TEMP_FACTOR 0.125f  /**< 温度转换系数（℃/LSB） */
#define BMI088_TEMP_OFFSET 23.0f  /**< 温度零点偏移（℃） */

#define BMI088_WRITE_ACCEL_REG_NUM 6  /**< 加速度计连续写寄存器数 */
#define BMI088_WRITE_GYRO_REG_NUM  6  /**< 陀螺仪连续写寄存器数 */

#define BMI088_GYRO_DATA_READY_BIT  0  /**< 陀螺仪数据就绪位 */
#define BMI088_ACCEL_DATA_READY_BIT 1  /**< 加速度计数据就绪位 */
#define BMI088_ACCEL_TEMP_DATA_READY_BIT 2  /**< 加速度计温度数据就绪位 */

#define BMI088_LONG_DELAY_TIME      80  /**< 长延时（ms） */
#define BMI088_COM_WAIT_SENSOR_TIME 150  /**< 通信等待传感器时间（ms） */

#define BMI088_ACCEL_IIC_ADDRESSE (0x18 << 1)  /**< 加速度计 I2C 地址（已含读写位偏移） */
#define BMI088_GYRO_IIC_ADDRESSE  (0x68 << 1)  /**< 陀螺仪 I2C 地址（已含读写位偏移） */

/* 加速度计量程灵敏度（m/s^2 / LSB） */
#define BMI088_ACCEL_3G_SEN  0.0008974358974f  /**< ±3g 量程灵敏度（m/s²/LSB） */
#define BMI088_ACCEL_6G_SEN  0.00179443359375f  /**< ±6g 量程灵敏度（m/s²/LSB） */
#define BMI088_ACCEL_12G_SEN 0.0035888671875f  /**< ±12g 量程灵敏度（m/s²/LSB） */
#define BMI088_ACCEL_24G_SEN 0.007177734375f  /**< ±24g 量程灵敏度（m/s²/LSB） */

/* 陀螺仪量程灵敏度（°/s / LSB）—— **本驱动对外统一用角度制** */
#define BMI088_GYRO_2000_SEN_DPS 0.06103515625f  /**< ±2000 dps 灵敏度（°/s/LSB） */
#define BMI088_GYRO_1000_SEN_DPS 0.030517578125f  /**< ±1000 dps 灵敏度（°/s/LSB） */
#define BMI088_GYRO_500_SEN_DPS  0.0152587890625f  /**< ±500 dps 灵敏度（°/s/LSB） */
#define BMI088_GYRO_250_SEN_DPS  0.00762939453125f  /**< ±250 dps 灵敏度（°/s/LSB） */
#define BMI088_GYRO_125_SEN_DPS  0.003814697265625f  /**< ±125 dps 灵敏度（°/s/LSB） */

/* 角度 ↔ 弧度换算 */
#define BMI088_DEG_TO_RAD 0.017453292519943295f  /**< 角度转弧度系数 */
#define BMI088_RAD_TO_DEG 57.29577951308232f  /**< 弧度转角度系数 */

/* 弧度制灵敏度（rad/s / LSB）。
   ⚠️ 当前业务**不使用**，保留仅为后续 AHRS 换算参考：
   `Components/Algorithm/Src/Quaternion.c` 的 QuaternionEKF_Update() 要求输入是 rad/s，
   而 `BMI088_Info.Gyro[]` 是 °/s —— 接姿态解算时必须先乘 BMI088_DEG_TO_RAD，
   否则积分出来的角度会大 57.3 倍。 */
#define BMI088_GYRO_2000_SEN 0.00106526443603169529841533860381f  /**< ±2000 dps 灵敏度（rad/s/LSB） */
#define BMI088_GYRO_1000_SEN 0.00053263221801584764920766930190693f  /**< ±1000 dps 灵敏度（rad/s/LSB） */
#define BMI088_GYRO_500_SEN  0.00026631610900792382460383465095346f  /**< ±500 dps 灵敏度（rad/s/LSB） */
#define BMI088_GYRO_250_SEN  0.00013315805450396191230191732547673f  /**< ±250 dps 灵敏度（rad/s/LSB） */
#define BMI088_GYRO_125_SEN  0.000066579027251980956150958662738366f  /**< ±125 dps 灵敏度（rad/s/LSB） */

/* Exported types ------------------------------------------------------------*/

/** @brief BMI088 初始化 / 配置错误码 */
typedef enum
{
    BMI088_NO_ERROR                     = 0x00,  /* 无错误                         */
    BMI088_ACCEL_PWR_CTRL_ERROR         = 0x01,  /* 加速度计电源控制写入失败        */
    BMI088_ACCEL_PWR_CONF_ERROR         = 0x02,  /* 加速度计电源配置写入失败        */
    BMI088_ACCEL_CONF_ERROR             = 0x03,  /* 加速度计工作模式写入失败        */
    BMI088_ACCEL_SELF_TEST_ERROR        = 0x04,  /* 加速度计自检失败                */
    BMI088_ACCEL_RANGE_ERROR            = 0x05,  /* 加速度计量程配置写入失败        */
    BMI088_INT1_IO_CTRL_ERROR           = 0x06,  /* 加速度计 INT1 引脚配置失败      */
    BMI088_INT_MAP_DATA_ERROR           = 0x07,  /* 加速度计中断映射写入失败        */
    BMI088_GYRO_RANGE_ERROR             = 0x08,  /* 陀螺仪量程配置写入失败          */
    BMI088_GYRO_BANDWIDTH_ERROR         = 0x09,  /* 陀螺仪带宽配置写入失败          */
    BMI088_GYRO_LPM1_ERROR              = 0x0A,  /* 陀螺仪功耗模式写入失败          */
    BMI088_GYRO_CTRL_ERROR              = 0x0B,  /* 陀螺仪中断使能写入失败          */
    BMI088_GYRO_INT3_INT4_IO_CONF_ERROR = 0x0C,  /* 陀螺仪 INT3/4 引脚配置失败      */
    BMI088_GYRO_INT3_INT4_IO_MAP_ERROR  = 0x0D,  /* 陀螺仪中断映射写入失败          */
    BMI088_SELF_TEST_ACCEL_ERROR        = 0x80,  /* 加速度计自检结果异常            */
    BMI088_SELF_TEST_GYRO_ERROR         = 0x40,  /* 陀螺仪自检结果异常              */
    BMI088_NO_SENSOR                    = 0xFF,  /* 未检测到传感器（芯片 ID 不匹配）*/
} BMI088_Status_e;

/** @brief IMU 原始传感器数据（16 位有符号整数） */
typedef struct
{
    int16_t Accel_X;  /**< 加速度 X 轴（m/s²） */
    int16_t Accel_Y;  /**< 加速度 Y 轴（m/s²） */
    int16_t Accel_Z;  /**< 加速度 Z 轴（m/s²） */
    int16_t Gyro_X;  /**< 角速度 X 轴（°/s） */
    int16_t Gyro_Y;  /**< 角速度 Y 轴（°/s） */
    int16_t Gyro_Z;  /**< 角速度 Z 轴（°/s） */
    int16_t Temperature;  /**< 温度（℃） */
} MPU_Info_Typedef;

/** @brief BMI088 完整数据（物理单位 + 原始值 + 零偏） */
typedef struct
{
    bool Offsets_Init;              /* 零偏校准完成标志（仅陀螺仪）             */
    float Accel[3];                 /* 加速度（m/s^2，已低通滤波）              */
    float Gyro[3];                  /* 角速度（°/s，**已减零偏 + 已低通滤波**）  */
    float Temperature;              /* 温度（℃）                                */
    MPU_Info_Typedef MPU_Info;      /* 原始 ADC 值                              */
    float Offsets_Gyro_X;           /* 陀螺仪 X 轴零偏（°/s）                  */
    float Offsets_Gyro_Y;           /* 陀螺仪 Y 轴零偏（°/s）                  */
    float Offsets_Gyro_Z;           /* 陀螺仪 Z 轴零偏（°/s）                  */
} BMI088_Info_Typedef;

/* Exported variables --------------------------------------------------------*/

extern BMI088_Info_Typedef BMI088_Info;

/* Exported functions prototypes ---------------------------------------------*/

/**
  * @brief 初始化 BMI088（加速度计 + 陀螺仪），单次尝试
  * @retval BMI088_NO_ERROR(0) 成功；其他值为错误码（BMI088_Status_e）
  * @note  只尝试一次、不循环重试：失败时调用方应 osDelay 后重试，不能忙等，
  *        否则高优先级 ImuTask 会饿死其它任务。**不包含零偏校准**，校准由
  *        BMI088_CalibrateGyro() 单独做（需要任务上下文用 osDelay 让出 CPU）。
  */
uint8_t BMI088_Init(void);

/**
  * @brief  陀螺仪零偏校准（开机自动采集 + 静止检测）
  * @param  max_retry 最大重试次数；传 0 表示无限重试直到成功
  * @retval 1 = 校准成功；0 = 全部重试都失败（机器一直在动）
  * @note   每次采集 N 个样本求均值，并检查样本波动是否小于静止阈值。
  *         机器在动时波动会超阈值 → 丢弃本次结果、延时后重试。
  *         校准期间任务会 osDelay 让出 CPU，不会饿死其它任务。
  */
uint8_t BMI088_CalibrateGyro(uint8_t max_retry);

/**
  * @brief 读取一次六轴 + 温度数据，结果写入 BMI088_Info（全局）
  * @note  内部用芯片 ID 校验 SPI 通信；校验失败时**不覆盖上一次的有效数据**，
  *        调用方可通过 BMI088_Info.Offsets_Init 与返回值判断数据是否新鲜。
  */
uint8_t BMI088_Info_Update(BMI088_Info_Typedef *BMI088_Info);

#ifdef __cplusplus
}
#endif

#endif /* DEVICE_BMI088_H */
