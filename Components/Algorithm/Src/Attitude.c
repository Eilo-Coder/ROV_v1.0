/**
  ******************************************************************************
  * @file    Attitude.c
  * @brief   互补滤波姿态解算（陀螺仪积分 + 加速度计修正）
  * @note    接口说明与设计取舍见 Attitude.h 头部注释。
  *
  *          本文件用到 <math.h> 的 sqrtf / atan2f / fabsf，
  *          因此 CMakeLists.txt 里必须链接数学库（`target_link_libraries(... m)`），
  *          否则链接阶段会报 undefined reference。
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "Attitude.h"
#include "app_config.h"
#include <math.h>

/* Private defines -----------------------------------------------------------*/

/** @brief 角度 → 弧度 */
#define ATT_DEG_TO_RAD   0.017453292519943295f
/** @brief 弧度 → 角度 */
#define ATT_RAD_TO_DEG   57.29577951308232f
/** @brief 标准重力加速度（m/s²） */
#define ATT_GRAVITY      9.80665f
/** @brief 角度归一化上限（弧度），即 ±180° */
#define ATT_PI           3.14159265358979323846f

/* Private variables ---------------------------------------------------------*/

static bool     s_Initialized = false;
/** @brief 连续满足静止条件的帧数；达到 ATT_STILL_CONFIRM_FRAMES 才算确认静止 */
static uint32_t s_StillCount  = 0U;

Attitude_Info_TypeDef Attitude_Info;

/* Private function prototypes -----------------------------------------------*/

static float Attitude_WrapPi(float rad);

/* Public functions ----------------------------------------------------------*/

/**
  * @brief  复位姿态（角度清零）
  */
void Attitude_Init(void)
{
    Attitude_Info.roll_rad    = 0.0f;
    Attitude_Info.pitch_rad   = 0.0f;
    Attitude_Info.yaw_rad     = 0.0f;
    Attitude_Info.roll_deg    = 0.0f;
    Attitude_Info.pitch_deg   = 0.0f;
    Attitude_Info.yaw_deg     = 0.0f;
    Attitude_Info.Accel_Valid = false;
    Attitude_Info.Still       = false;

    for (int i = 0; i < 3; i++)
    {
        Attitude_Info.Bias_dps[i] = 0.0f;
    }

    s_Initialized = false;
    s_StillCount  = 0U;
}

/**
  * @brief  只把航向角归零（不影响 roll / pitch 和零偏估计）
  */
void Attitude_ResetYaw(void)
{
    Attitude_Info.yaw_rad = 0.0f;
    Attitude_Info.yaw_deg = 0.0f;
}

/**
  * @brief  互补滤波姿态更新
  * @param  gyro_dps   三轴角速度（°/s）
  * @param  accel_mps2 三轴加速度（m/s²）
  * @param  dt         采样间隔（秒）
  */
void Attitude_Update(const float gyro_dps[3], const float accel_mps2[3], float dt)
{
    float ax = accel_mps2[0];
    float ay = accel_mps2[1];
    float az = accel_mps2[2];
    float acc_norm;
    float acc_roll;
    float acc_pitch;
    bool  acc_ok;
    bool  gyro_still;
    float gx;
    float gy;
    float gz;

    /* ---- 0. 扣掉在线零偏估计 ----
       开机校准只测一次零偏，之后它会随温度缓慢变化；这里再减一个
       在线跟踪出来的修正量，让"静止时读数为 0"这件事长期成立。 */
    gx = gyro_dps[0] - Attitude_Info.Bias_dps[0];
    gy = gyro_dps[1] - Attitude_Info.Bias_dps[1];
    gz = gyro_dps[2] - Attitude_Info.Bias_dps[2];

    /* ---- 1. 陀螺仪积分：把角度往前推一小步 ----
       陀螺仪单位是 °/s，先转成 rad/s 才能和弧度制的角度相加。 */
    Attitude_Info.roll_rad  += gx * ATT_DEG_TO_RAD * dt;
    Attitude_Info.pitch_rad += gy * ATT_DEG_TO_RAD * dt;
    Attitude_Info.yaw_rad   += gz * ATT_DEG_TO_RAD * dt;

    /* ---- 2. 加速度计求参考角 ----
       静止时加速度计测到的就是重力，用它的方向可以反推 roll / pitch。
       模长必须接近 1g 才可信：剧烈加速、撞击时模长会明显偏离，
       那种情况下把运动当成重力会把姿态拉歪，所以本帧不修正。 */
    acc_norm = sqrtf(ax * ax + ay * ay + az * az);
    acc_ok   = (fabsf(acc_norm - ATT_GRAVITY) < ATT_ACC_NORM_TOLERANCE);

    if (acc_ok)
    {
        /* 加速度计推出的参考角：
             roll  = atan2(ay, az)
             pitch = atan2(-ax, sqrt(ay² + az²))
           这是重力向量在机体坐标系下的标准反解。 */
        acc_roll  = atan2f(ay, az);
        acc_pitch = atan2f(-ax, sqrtf(ay * ay + az * az));

        if (s_Initialized == false)
        {
            /* 首次有效帧：直接用加速度计的结果初始化，避免从 0 慢慢收敛 */
            Attitude_Info.roll_rad  = acc_roll;
            Attitude_Info.pitch_rad = acc_pitch;
            Attitude_Info.yaw_rad   = 0.0f;
            s_Initialized           = true;
        }
        else
        {
            /* ---- 3. 互补：把陀螺积分的结果往加速度计那边拉一点 ----
               alpha 很小 → 短期听陀螺仪的（响应快），长期听加速度计的（不漂）。 */
            Attitude_Info.roll_rad  += ATT_CF_ALPHA * (acc_roll  - Attitude_Info.roll_rad);
            Attitude_Info.pitch_rad += ATT_CF_ALPHA * (acc_pitch - Attitude_Info.pitch_rad);
            /* yaw 不修：加速度计测不到绕重力轴的旋转，只能靠下面的零偏跟踪 */
        }
    }

    /* ---- 4. 静止判定 + 在线零偏跟踪 ----
       判据：三轴角速度（已扣零偏估计）都很小，且加速度模长接近 1g。
       连续满足 ATT_STILL_CONFIRM_FRAMES 帧才算确认，防抖。 */
    gyro_still = (fabsf(gx) < ATT_STILL_GYRO_DPS) &&
                 (fabsf(gy) < ATT_STILL_GYRO_DPS) &&
                 (fabsf(gz) < ATT_STILL_GYRO_DPS);

    if (gyro_still && acc_ok)
    {
        if (s_StillCount < ATT_STILL_CONFIRM_FRAMES)
        {
            s_StillCount++;
        }
    }
    else
    {
        s_StillCount = 0U;
    }

    Attitude_Info.Still = (s_StillCount >= ATT_STILL_CONFIRM_FRAMES);

    if (Attitude_Info.Still)
    {
        /* 4.1 在线零偏跟踪：静止时的陀螺读数就是零偏，缓慢并入估计。
               速率很慢（时间常数约 1 s），不会把噪声当成零偏吸收掉。
               注意这里用的是**未扣零偏**的 gyro_dps，减去当前估计得到残差。 */
        Attitude_Info.Bias_dps[0] += ATT_BIAS_TRACK_ALPHA * (gyro_dps[0] - Attitude_Info.Bias_dps[0]);
        Attitude_Info.Bias_dps[1] += ATT_BIAS_TRACK_ALPHA * (gyro_dps[1] - Attitude_Info.Bias_dps[1]);
        Attitude_Info.Bias_dps[2] += ATT_BIAS_TRACK_ALPHA * (gyro_dps[2] - Attitude_Info.Bias_dps[2]);

#if (ATT_YAW_FREEZE_WHEN_STILL != 0)
        /* 4.2 静止冻结：把上面第 1 步积分进去的 yaw 撤回本拍增量，
               这样即使零偏估计还有残差，静止时 yaw 也不会继续累积。
               roll / pitch 有加速度计修正，不受影响。 */
        Attitude_Info.yaw_rad -= gz * ATT_DEG_TO_RAD * dt;
#endif
    }

    /* ---- 5. 角度归一化到 (-180°, +180°] ---- */
    Attitude_Info.roll_rad  = Attitude_WrapPi(Attitude_Info.roll_rad);
    Attitude_Info.pitch_rad = Attitude_WrapPi(Attitude_Info.pitch_rad);
    Attitude_Info.yaw_rad   = Attitude_WrapPi(Attitude_Info.yaw_rad);

    /* ---- 6. 同步出角度制的值，调试时直接看这三个 ---- */
    Attitude_Info.roll_deg  = Attitude_Info.roll_rad  * ATT_RAD_TO_DEG;
    Attitude_Info.pitch_deg = Attitude_Info.pitch_rad * ATT_RAD_TO_DEG;
    Attitude_Info.yaw_deg   = Attitude_Info.yaw_rad   * ATT_RAD_TO_DEG;

    Attitude_Info.Accel_Valid = acc_ok;
}

/* Private functions ---------------------------------------------------------*/

/**
  * @brief  把角度归一化到 (-π, +π]
  * @param  rad 待归一化的角度（弧度）
  * @retval 归一化后的角度
  * @note   浮点取模容易在边界出错，用"循环加减"实现，范围有限（几圈内）足够稳。
  */
static float Attitude_WrapPi(float rad)
{
    while (rad > ATT_PI)
    {
        rad -= 2.0f * ATT_PI;
    }
    while (rad <= -ATT_PI)
    {
        rad += 2.0f * ATT_PI;
    }
    return rad;
}
