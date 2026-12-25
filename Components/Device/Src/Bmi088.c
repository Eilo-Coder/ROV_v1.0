/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : Bmi088.c
  * @brief          : BMI088 六轴 IMU 驱动（SPI 初始化 + 数据更新 + 零偏校准）
  ******************************************************************************
  * @attention      : 无
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "Bmi088.h"
#include "bsp_gpio.h"
#include "bsp_spi.h"
#include "bsp_dwt.h"
#include "cmsis_os2.h"
#include "app_config.h"
#include "LPF.h"

/* Private function prototypes -----------------------------------------------*/

static BMI088_Status_e BMI088_Accel_Init(void);
static BMI088_Status_e BMI088_Gyro_Init(void);
static void BMI088_InitDelay_ms(uint32_t ms);
static void BMI088_Accel_Write_Single_Reg(uint8_t reg, uint8_t data);
static void BMI088_Accel_Read_Single_Reg(uint8_t reg, uint8_t *data);
static void BMI088_Accel_Read_Multi_Reg(uint8_t reg, uint8_t *data, uint8_t len);
static void BMI088_Gyro_Write_Single_Reg(uint8_t reg, uint8_t data);
static void BMI088_Gyro_Read_Single_Reg(uint8_t reg, uint8_t *data);
static void BMI088_Gyro_Read_Multi_Reg(uint8_t reg, uint8_t *data, uint8_t len);
static void BMI088_Write_Single_Reg(uint8_t reg, uint8_t data);
static void BMI088_Read_Single_Reg(uint8_t reg, uint8_t *return_data);
static void BMI088_Read_Multi_Reg(uint8_t reg, uint8_t *buf, uint8_t len);

/* Private variables ---------------------------------------------------------*/

static float BMI088_ACCEL_SEN = BMI088_ACCEL_6G_SEN;
static float BMI088_GYRO_SEN  = BMI088_GYRO_2000_SEN_DPS;   /* °/s / LSB */

/* 陀螺仪三轴低通滤波器。滤波状态是驱动内部状态，调用方只读 Gyro[] 即可。 */
static LowPassFilter1p_Info_TypeDef BMI088_Gyro_LPF[3];

/* 加速度计三轴低通滤波器。
   陀螺仪早先已经配了 47 Hz 带宽 + 软件低通，加速度计却一直是 1600 Hz 原始输出，
   噪声直接灌进 atan2 —— 这是 roll / pitch 抖动的直接来源（详见配置表下方注释）。 */
static LowPassFilter1p_Info_TypeDef BMI088_Accel_LPF[3];

BMI088_Info_Typedef BMI088_Info;

/** @brief 加速度计寄存器配置表 [地址, 写入值, 校验失败错误码]
  *
  * @note  带宽档位从 1600 Hz 降到 **50 Hz**（`BMI088_ACCEL_50_HZ`）。
  *
  *        原因：加速度计是 roll / pitch 的唯一长期参考，它的方向直接决定姿态角。
  *        1600 Hz 带宽意味着**任何振动都会被完整收进来**——ROV 螺旋桨一转，
  *        振动能量全部变成姿态抖动。
  *
  *        2026-12-05 实测（板子静止，200 帧）：
  *            原始 LSB 标准差 19.7 ~ 23.3，峰峰值 120 ~ 145
  *            折算角度噪声 0.21 ~ 0.24°  ← 靠互补滤波硬压到 0.024°
  *
  *        噪声功率与带宽成正比，标准差与 sqrt(带宽) 成正比：
  *            1600 Hz → 50 Hz  理论降噪 sqrt(1600/50) = **5.7 倍**
  *
  *        代价：加速度计本身滞后约 3~4 ms。但互补滤波短期靠陀螺仪（`ATT_CF_ALPHA=0.02`，
  *        时间常数 0.1 s），这个滞后对姿态输出没有可见影响。
  *
  *        ⚠️ 若要做撞击检测 / 高频振动分析，需要高带宽：改回 `BMI088_ACCEL_1600_HZ`
  *        并同步调小 `IMU_ACCEL_LPF_ALPHA`，否则 roll / pitch 会明显抖动。
  */
static uint8_t Accel_Register_ConfigurationData_ErrorStatus[BMI088_WRITE_ACCEL_REG_NUM][3] =
{
    {BMI088_ACCEL_PWR_CTRL,  BMI088_ACCEL_ENABLE_ACCEL_ON,  BMI088_ACCEL_PWR_CTRL_ERROR},
    {BMI088_ACCEL_PWR_CONF,  BMI088_ACCEL_PWR_ACTIVE_MODE,   BMI088_ACCEL_PWR_CONF_ERROR},
    {BMI088_ACCEL_CONF,      (BMI088_ACCEL_NORMAL | BMI088_ACCEL_50_HZ | BMI088_ACCEL_CONF_MUST_Set), BMI088_ACCEL_CONF_ERROR},
    {BMI088_ACCEL_RANGE,     BMI088_ACCEL_RANGE_6G,          BMI088_ACCEL_RANGE_ERROR},
    {BMI088_INT1_IO_CTRL,    (BMI088_ACCEL_INT1_IO_ENABLE | BMI088_ACCEL_INT1_GPIO_PP | BMI088_ACCEL_INT1_GPIO_LOW), BMI088_INT1_IO_CTRL_ERROR},
    {BMI088_INT_MAP_DATA,    BMI088_ACCEL_INT1_DRDY_INTERRUPT, BMI088_INT_MAP_DATA_ERROR}
};

/** @brief 陀螺仪寄存器配置表 [地址, 写入值, 校验失败错误码]
  *
  * @note  带宽档位从 230 Hz 降到 **47 Hz**（`BMI088_GYRO_400_47_HZ`）。
  *
  *        原因：任务 2 ms 采一次 = 500 Hz，230 Hz 带宽内的噪声会被全部采进来。
  *        2026-12-05 实测静止噪声标准差 0.57 deg/s（≈9.5 LSB），是 230 Hz 理论值
  *        （0.27 deg/s）的两倍多。按手册噪声密度 0.014 deg/s/sqrt(Hz) 反推：
  *          230 Hz → 0.27 deg/s
  *           47 Hz → 0.12 deg/s   ← 现在
  *           23 Hz → 0.085 deg/s
  *
  *        47 Hz 对 ROV 定深/定姿这类慢变信号足够；再加一层软件低通（见
  *        `IMU_GYRO_LPF_ALPHA`）进一步压噪声。代价是相位滞后约 3~4 ms，可忽略。
  *
  *        ⚠️ 若要做快速姿态机动，需要更高带宽：改回 `BMI088_GYRO_2000_230_HZ`
  *        并同步调大 `IMU_GYRO_LPF_ALPHA`，否则噪声会明显回来。
  */
static uint8_t Gyro_Register_ConfigurationData_ErrorStatus[BMI088_WRITE_GYRO_REG_NUM][3] =
{
    {BMI088_GYRO_RANGE,              BMI088_GYRO_2000,                                          BMI088_GYRO_RANGE_ERROR},
    {BMI088_GYRO_BANDWIDTH,          (BMI088_GYRO_400_47_HZ | BMI088_GYRO_BANDWIDTH_MUST_Set),  BMI088_GYRO_BANDWIDTH_ERROR},
    {BMI088_GYRO_LPM1,               BMI088_GYRO_NORMAL_MODE,                                   BMI088_GYRO_LPM1_ERROR},
    {BMI088_GYRO_CTRL,               BMI088_DRDY_ON,                                            BMI088_GYRO_CTRL_ERROR},
    {BMI088_GYRO_INT3_INT4_IO_CONF,  (BMI088_GYRO_INT3_GPIO_PP | BMI088_GYRO_INT3_GPIO_LOW),    BMI088_GYRO_INT3_INT4_IO_CONF_ERROR},
    {BMI088_GYRO_INT3_INT4_IO_MAP,   BMI088_GYRO_DRDY_IO_INT3,                                  BMI088_GYRO_INT3_INT4_IO_MAP_ERROR}
};

/* Public functions ----------------------------------------------------------*/

/**
  * @brief  BMI088 初始化（加速度计 + 陀螺仪），单次尝试
  * @note   与 2603 参考固件一致：只尝试一次并返回错误码，绝不在驱动内死等重试。
  *         这样 SPI/传感器异常时 ImuTask 能 osDelay 让出 CPU，不会饿死其它任务；
  *         有界重试由 ImuTaskFunction 完成。
  *         **不在这里做零偏校准**——校准要采几千个样本并用 osDelay 让出 CPU。
  *         低通滤波器先初始化，保证传感器不在线时 BMI088_Info_Update() 也不会
  *         操作未初始化的滤波状态。
  */
uint8_t BMI088_Init(void)
{
    BMI088_Status_e status;
    uint8_t i;

    /* 初始化三轴低通滤波器。Initialized 由 LowPassFilter1p_Init 之外首次 Update 置位，
       所以这里只需设好系数——第一次读数时滤波器会用输入值初始化输出，不会从 0 起步。 */
    for (i = 0U; i < 3U; i++)
    {
        BMI088_Gyro_LPF[i].Initialized = false;
        LowPassFilter1p_Init(&BMI088_Gyro_LPF[i], IMU_GYRO_LPF_ALPHA);

        BMI088_Accel_LPF[i].Initialized = false;
        LowPassFilter1p_Init(&BMI088_Accel_LPF[i], IMU_ACCEL_LPF_ALPHA);
    }

    status  = BMI088_Accel_Init();
    status |= BMI088_Gyro_Init();

    return (uint8_t)status;
}

/**
  * @brief  更新 BMI088 数据（加速度 + 温度 + 陀螺仪）
  * @param  BMI088_Info: 数据输出结构体
  * @retval 1=本帧有效，0=陀螺仪 ID 校验失败（通信异常，整帧放弃）
  * @note   **先读进局部缓冲、全部校验通过后才写进输出结构体**，避免"读一半失败"
  *         导致加速度计与陀螺仪来自不同采样时刻的数据被拼接在一起。
  *         校验失败时整个结构体保持上一次的有效值不变。
  */
uint8_t BMI088_Info_Update(BMI088_Info_Typedef *BMI088_Info)
{
    uint8_t buf[8];
    int16_t accel_raw[3];
    int16_t gyro_raw[3];
    int16_t temp_raw;

    /* 读加速度计原始值（AX_L~AZ_H，6 字节） */
    BMI088_Accel_Read_Multi_Reg(BMI088_ACCEL_XOUT_L, buf, 6);
    accel_raw[0] = (int16_t)((uint16_t)((uint16_t)buf[1] << 8) | buf[0]);
    accel_raw[1] = (int16_t)((uint16_t)((uint16_t)buf[3] << 8) | buf[2]);
    accel_raw[2] = (int16_t)((uint16_t)((uint16_t)buf[5] << 8) | buf[4]);

    /* 读陀螺仪原始值（从 0x00 开始 8 字节，数据在 0x02~0x07）。
       芯片 ID 校验同时充当 SPI 通信校验：读不到 0x0F 说明这一帧不可信。 */
    BMI088_Gyro_Read_Multi_Reg(BMI088_GYRO_CHIP_ID, buf, 8);
    if (buf[0] != BMI088_GYRO_CHIP_ID_VALUE)
    {
        return 0U;                          /* 通信异常：整体放弃，保留上次数据 */
    }
    gyro_raw[0] = (int16_t)((uint16_t)((uint16_t)buf[3] << 8) | buf[2]);
    gyro_raw[1] = (int16_t)((uint16_t)((uint16_t)buf[5] << 8) | buf[4]);
    gyro_raw[2] = (int16_t)((uint16_t)((uint16_t)buf[7] << 8) | buf[6]);

    /* 读温度（11 位有符号，2 字节：高字节全 8 位 + 低字节高 3 位） */
    BMI088_Accel_Read_Multi_Reg(BMI088_TEMP_M, buf, 2);
    temp_raw = (int16_t)((uint16_t)((uint16_t)buf[0] << 3) | (buf[1] >> 5));
    if (temp_raw > 1023)
    {
        temp_raw -= 2048;                   /* 11 位补码的符号扩展 */
    }

    /* ---- 全部校验通过，一次性写入输出结构体 ---- */
    BMI088_Info->MPU_Info.Accel_X = accel_raw[0];
    BMI088_Info->MPU_Info.Accel_Y = accel_raw[1];
    BMI088_Info->MPU_Info.Accel_Z = accel_raw[2];
    BMI088_Info->MPU_Info.Gyro_X  = gyro_raw[0];
    BMI088_Info->MPU_Info.Gyro_Y  = gyro_raw[1];
    BMI088_Info->MPU_Info.Gyro_Z  = gyro_raw[2];
    BMI088_Info->MPU_Info.Temperature = temp_raw;

    /* 转换为物理单位：加速度 m/s^2，陀螺仪 °/s 并减去零偏。
       加速度计不做零偏修正（见 Bmi088.h 结构体注释的说明），只做低通滤波。 */
    BMI088_Info->Accel[0] = LowPassFilter1p_Update(&BMI088_Accel_LPF[0],
                            BMI088_ACCEL_SEN * (float)accel_raw[0]);
    BMI088_Info->Accel[1] = LowPassFilter1p_Update(&BMI088_Accel_LPF[1],
                            BMI088_ACCEL_SEN * (float)accel_raw[1]);
    BMI088_Info->Accel[2] = LowPassFilter1p_Update(&BMI088_Accel_LPF[2],
                            BMI088_ACCEL_SEN * (float)accel_raw[2]);

    /* 顺序很重要：**先减零偏，再低通滤波**。
       反过来的话滤波器会把零偏和真实角速度一起平滑，等于把校准结果又混了回去。 */
    BMI088_Info->Gyro[0]  = LowPassFilter1p_Update(&BMI088_Gyro_LPF[0],
                            BMI088_GYRO_SEN * (float)gyro_raw[0] - BMI088_Info->Offsets_Gyro_X);
    BMI088_Info->Gyro[1]  = LowPassFilter1p_Update(&BMI088_Gyro_LPF[1],
                            BMI088_GYRO_SEN * (float)gyro_raw[1] - BMI088_Info->Offsets_Gyro_Y);
    BMI088_Info->Gyro[2]  = LowPassFilter1p_Update(&BMI088_Gyro_LPF[2],
                            BMI088_GYRO_SEN * (float)gyro_raw[2] - BMI088_Info->Offsets_Gyro_Z);

    BMI088_Info->Temperature = (float)temp_raw * BMI088_TEMP_FACTOR + BMI088_TEMP_OFFSET;
    return 1U;
}

/* Private functions ---------------------------------------------------------*/

/**
  * @brief 初始化阶段毫秒延时
  * @note  调度器已运行时用 osDelay 让出 CPU（ImuTask 是最高优先级，忙等会饿死
  *        所有低优先级任务）；调度器未启动时才退回 DWT 忙等。
  */
static void BMI088_InitDelay_ms(uint32_t ms)
{
    if (osKernelGetState() == osKernelRunning)
    {
        (void)osDelay(ms);
    }
    else
    {
        DWT_Delay_ms(ms);
    }
}

/**
  * @brief  初始化加速度计（通信检测 → 软件复位 → 写配置 → 逐项校验）
  * @retval BMI088_NO_ERROR 或错误码
  */
static BMI088_Status_e BMI088_Accel_Init(void)
{
    uint8_t res = 0;

    /* 检测通信：读芯片 ID（0x00，期望 0x1E） */
    BMI088_Accel_Read_Single_Reg(BMI088_ACCEL_CHIP_ID, &res);
    DWT_Delay_us(BMI088_COM_WAIT_SENSOR_TIME);
    BMI088_Accel_Read_Single_Reg(BMI088_ACCEL_CHIP_ID, &res);
    DWT_Delay_us(BMI088_COM_WAIT_SENSOR_TIME);

    /* 软件复位（写 0xB6 到 0x7E），等待 80ms（让出 CPU，不忙等） */
    BMI088_Accel_Write_Single_Reg(BMI088_ACCEL_SOFTRESET, BMI088_ACCEL_SOFTRESET_VALUE);
    BMI088_InitDelay_ms(BMI088_LONG_DELAY_TIME);

    /* 复位后再次检测通信 */
    BMI088_Accel_Read_Single_Reg(BMI088_ACCEL_CHIP_ID, &res);
    DWT_Delay_us(BMI088_COM_WAIT_SENSOR_TIME);
    BMI088_Accel_Read_Single_Reg(BMI088_ACCEL_CHIP_ID, &res);
    DWT_Delay_us(BMI088_COM_WAIT_SENSOR_TIME);

    if (res != BMI088_ACCEL_CHIP_ID_VALUE)
        return BMI088_NO_SENSOR;

    /* 写配置并逐项回读校验 */
    for (uint8_t i = 0; i < BMI088_WRITE_ACCEL_REG_NUM; i++)
    {
        BMI088_Accel_Write_Single_Reg(Accel_Register_ConfigurationData_ErrorStatus[i][0],
                                       Accel_Register_ConfigurationData_ErrorStatus[i][1]);
        DWT_Delay_us(BMI088_COM_WAIT_SENSOR_TIME);

        BMI088_Accel_Read_Single_Reg(Accel_Register_ConfigurationData_ErrorStatus[i][0], &res);
        DWT_Delay_us(BMI088_COM_WAIT_SENSOR_TIME);

        if (res != Accel_Register_ConfigurationData_ErrorStatus[i][1])
            return (BMI088_Status_e)Accel_Register_ConfigurationData_ErrorStatus[i][2];
    }

    return BMI088_NO_ERROR;
}

/**
  * @brief  初始化陀螺仪（通信检测 → 软件复位 → 写配置 → 逐项校验）
  * @retval BMI088_NO_ERROR 或错误码
  */
static BMI088_Status_e BMI088_Gyro_Init(void)
{
    uint8_t res = 0;

    /* 检测通信：读芯片 ID（0x00，期望 0x0F） */
    BMI088_Gyro_Read_Single_Reg(BMI088_GYRO_CHIP_ID, &res);
    DWT_Delay_us(BMI088_COM_WAIT_SENSOR_TIME);
    BMI088_Gyro_Read_Single_Reg(BMI088_GYRO_CHIP_ID, &res);
    DWT_Delay_us(BMI088_COM_WAIT_SENSOR_TIME);

    /* 软件复位（写 0xB6 到 0x14），等待 80ms（让出 CPU，不忙等） */
    BMI088_Gyro_Write_Single_Reg(BMI088_GYRO_SOFTRESET, BMI088_GYRO_SOFTRESET_VALUE);
    BMI088_InitDelay_ms(BMI088_LONG_DELAY_TIME);

    /* 复位后再次检测通信 */
    BMI088_Gyro_Read_Single_Reg(BMI088_GYRO_CHIP_ID, &res);
    DWT_Delay_us(BMI088_COM_WAIT_SENSOR_TIME);
    BMI088_Gyro_Read_Single_Reg(BMI088_GYRO_CHIP_ID, &res);
    DWT_Delay_us(BMI088_COM_WAIT_SENSOR_TIME);

    if (res != BMI088_GYRO_CHIP_ID_VALUE)
        return BMI088_NO_SENSOR;

    /* 写配置并逐项回读校验 */
    for (uint8_t i = 0; i < BMI088_WRITE_GYRO_REG_NUM; i++)
    {
        BMI088_Gyro_Write_Single_Reg(Gyro_Register_ConfigurationData_ErrorStatus[i][0],
                                      Gyro_Register_ConfigurationData_ErrorStatus[i][1]);
        DWT_Delay_us(BMI088_COM_WAIT_SENSOR_TIME);

        BMI088_Gyro_Read_Single_Reg(Gyro_Register_ConfigurationData_ErrorStatus[i][0], &res);
        DWT_Delay_us(BMI088_COM_WAIT_SENSOR_TIME);

        if (res != Gyro_Register_ConfigurationData_ErrorStatus[i][1])
            return (BMI088_Status_e)Gyro_Register_ConfigurationData_ErrorStatus[i][2];
    }

    return BMI088_NO_ERROR;
}

/**
  * @brief  陀螺仪零偏校准（开机自动采集 + 静止检测）
  * @param  max_retry 最大重试次数；传 0 表示无限重试直到成功
  * @retval 1 = 校准成功；0 = 全部重试都失败
  * @note   零偏随器件个体差异和温度变化，必须开机实测校准；
  *         使用固定预设值会在换板或温漂后失准，是零漂的主要来源。
  *
  *         做法：采 IMU_CALI_SAMPLES 个样本，用"单遍扫描"同时求均值和峰峰值，
  *         峰峰值小于 IMU_CALI_STILL_THRESHOLD 才认为机器是静止的，结果才采纳。
  *         机器在动时波动会超阈值 → 丢弃本次结果、osDelay 后重试。
  *
  *         注意：采样间隔用 osDelay 让出 CPU，绝不能用 DWT_Delay 死等——
  *         ImuTask 是 osPriorityRealtime，死等几秒会饿死所有低优先级任务。
  */
uint8_t BMI088_CalibrateGyro(uint8_t max_retry)
{
    uint8_t  buf[8];
    int16_t  raw[3];
    float    sum[3] = {0.0f, 0.0f, 0.0f};
    int16_t  vmin[3] = {32767, 32767, 32767};
    int16_t  vmax[3] = {-32768, -32768, -32768};
    uint32_t n = 0U;
    uint32_t valid = 0U;
    uint8_t  attempt = 0U;
    uint8_t  i;

    for (;;)
    {
        n = 0U;
        valid = 0U;
        sum[0] = sum[1] = sum[2] = 0.0f;
        vmin[0] = vmin[1] = vmin[2] = 32767;
        vmax[0] = vmax[1] = vmax[2] = -32768;

        for (n = 0U; n < IMU_CALI_SAMPLES; n++)
        {
            BMI088_Gyro_Read_Multi_Reg(BMI088_GYRO_CHIP_ID, buf, 8);
            if (buf[0] != BMI088_GYRO_CHIP_ID_VALUE)
            {
                osDelay(1U);                /* 通信失败：这个样本作废，等一下再试 */
                continue;
            }

            raw[0] = (int16_t)((uint16_t)((uint16_t)buf[3] << 8) | buf[2]);
            raw[1] = (int16_t)((uint16_t)((uint16_t)buf[5] << 8) | buf[4]);
            raw[2] = (int16_t)((uint16_t)((uint16_t)buf[7] << 8) | buf[6]);

            for (i = 0U; i < 3U; i++)
            {
                sum[i] += BMI088_GYRO_SEN * (float)raw[i];
                if (raw[i] < vmin[i]) { vmin[i] = raw[i]; }
                if (raw[i] > vmax[i]) { vmax[i] = raw[i]; }
            }
            valid++;

            /* 避免同一寄存器值被连续计入几十次，校准窗口约 1 s。 */
            osDelay(1U);
        }

        /* 有效样本太少说明 SPI 不稳定，本次结果不可信 */
        if (valid < (IMU_CALI_SAMPLES / 2U))
        {
            osDelay(IMU_CALI_RETRY_DELAY_MS);
        }
        /* 峰峰值超阈值 = 机器在动，采到的不是零偏而是运动 */
        else if (((int32_t)vmax[0] - (int32_t)vmin[0] > (int32_t)IMU_CALI_STILL_THRESHOLD) ||
                 ((int32_t)vmax[1] - (int32_t)vmin[1] > (int32_t)IMU_CALI_STILL_THRESHOLD) ||
                 ((int32_t)vmax[2] - (int32_t)vmin[2] > (int32_t)IMU_CALI_STILL_THRESHOLD))
        {
            osDelay(IMU_CALI_RETRY_DELAY_MS);
        }
        else
        {
            /* 静止：采纳均值作为零偏 */
            BMI088_Info.Offsets_Gyro_X = sum[0] / (float)valid;
            BMI088_Info.Offsets_Gyro_Y = sum[1] / (float)valid;
            BMI088_Info.Offsets_Gyro_Z = sum[2] / (float)valid;
            BMI088_Info.Offsets_Init    = true;
            return 1U;
        }

        attempt++;
        if ((max_retry != 0U) && (attempt >= max_retry))
        {
            /* 校准失败：Offsets 保持 0，Offsets_Init 保持 false，
               调用方能据此判断"陀螺仪数据带未修正偏差"，而不是误以为已校准。 */
            return 0U;
        }
    }
}

/* SPI 片选封装 --------------------------------------------------------------*/

/* BMI088 的 SPI 读时序要求：发完寄存器地址（bit7=1）后必须再发一个 dummy 字节，
   从第三个字节开始才是有效数据。加速度计严格遵守这个时序；陀螺仪在连续读时
   地址自增，不需要额外的 dummy（0x00 起的连续读刚好用保留字节对齐）。
   这两个差异是本文件最容易写错的地方，改动时务必对照 datasheet。 */

/** @brief 加速度计写单寄存器（CS 拉低 → 写 → 释放） */
static void BMI088_Accel_Write_Single_Reg(uint8_t reg, uint8_t data)
{
    BMI088_ACCEL_CS_LOW();
    BMI088_Write_Single_Reg(reg, data);
    BMI088_ACCEL_CS_HIGH();
}

/** @brief 加速度计读单寄存器（地址 → dummy → 有效数据） */
static void BMI088_Accel_Read_Single_Reg(uint8_t reg, uint8_t *data)
{
    BMI088_ACCEL_CS_LOW();
    (void)BSP_SPI1_Transfer((uint8_t)(reg | 0x80U));
    (void)BSP_SPI1_Transfer(0x55U);         /* dummy */
    *data = BSP_SPI1_Transfer(0x55U);
    BMI088_ACCEL_CS_HIGH();
}

/**
  * @brief 加速度计多字节读（地址 → dummy → 连续读 len 字节）
  * @note  原实现在这里先发了一次 `reg | 0x80`，再调用 BMI088_Read_Multi_Reg()
  *        而后者内部**又发了一次** `reg | 0x80`，等于多发了一个字节——
  *        第一个字节（dummy）被当成地址重复发送，导致读回的数据整体错开一位，
  *        三轴会互相串值。这里改成只发一次地址 + 一次 dummy。
  */
static void BMI088_Accel_Read_Multi_Reg(uint8_t reg, uint8_t *data, uint8_t len)
{
    BMI088_ACCEL_CS_LOW();
    (void)BSP_SPI1_Transfer((uint8_t)(reg | 0x80U));
    (void)BSP_SPI1_Transfer(0x55U);         /* dummy：加速度计读必须占掉这一拍 */
    while (len != 0U)
    {
        *data = BSP_SPI1_Transfer(0x55U);
        data++;
        len--;
    }
    BMI088_ACCEL_CS_HIGH();
}

/** @brief 陀螺仪写单寄存器 */
static void BMI088_Gyro_Write_Single_Reg(uint8_t reg, uint8_t data)
{
    BMI088_GYRO_CS_LOW();
    BMI088_Write_Single_Reg(reg, data);
    BMI088_GYRO_CS_HIGH();
}

/** @brief 陀螺仪读单寄存器 */
static void BMI088_Gyro_Read_Single_Reg(uint8_t reg, uint8_t *data)
{
    BMI088_GYRO_CS_LOW();
    BMI088_Read_Single_Reg(reg, data);
    BMI088_GYRO_CS_HIGH();
}

/** @brief 陀螺仪多字节读（地址 → 连续读 len 字节，无 dummy） */
static void BMI088_Gyro_Read_Multi_Reg(uint8_t reg, uint8_t *data, uint8_t len)
{
    BMI088_GYRO_CS_LOW();
    BMI088_Read_Multi_Reg(reg, data, len);
    BMI088_GYRO_CS_HIGH();
}

/* SPI 底层操作 --------------------------------------------------------------*/

/**
  * @brief  SPI 写单寄存器（发送 reg → 发送 data）
  * @note   写操作 bit7 = 0，由调用方传入未置位的 reg。
  */
static void BMI088_Write_Single_Reg(uint8_t reg, uint8_t data)
{
    (void)BSP_SPI1_Transfer(reg);
    (void)BSP_SPI1_Transfer(data);
}

/**
  * @brief  SPI 读单寄存器（发送 reg|0x80 → 读一字节）
  * @note   陀螺仪用；加速度计需要额外 dummy 字节，走 BMI088_Accel_Read_Single_Reg()。
  */
static void BMI088_Read_Single_Reg(uint8_t reg, uint8_t *return_data)
{
    (void)BSP_SPI1_Transfer((uint8_t)(reg | 0x80U));
    *return_data = BSP_SPI1_Transfer(0x55U);
}

/**
  * @brief  SPI 读多字节（发送 reg|0x80 → 循环读 len 字节，地址自动递增）
  * @note   陀螺仪用；加速度计要占掉一个 dummy 字节，走 BMI088_Accel_Read_Multi_Reg()。
  */
static void BMI088_Read_Multi_Reg(uint8_t reg, uint8_t *buf, uint8_t len)
{
    (void)BSP_SPI1_Transfer((uint8_t)(reg | 0x80U));

    while (len != 0U)
    {
        *buf = BSP_SPI1_Transfer(0x55U);
        buf++;
        len--;
    }
}
