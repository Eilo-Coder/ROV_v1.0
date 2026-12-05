/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : Quaternion.c
  * @brief          : 四元数 EKF 姿态解算模块（陀螺仪 + 加速度计融合）
  ******************************************************************************
  * @attention      : 依赖 Kalman_Filter 和 CMSIS-DSP 矩阵运算
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "Quaternion.h"
#include "Kalman_Filter.h"
#include "arm_math.h"

/* Private define -------------------------------------------------------------*/

/** @brief 数值限幅宏（x 超限则钳位到 [min, max]），本文件局部定义，避免跨模块依赖 PID.h */
#define VAL_LIMIT(x, min, max) do {        \
    if ((x) > (max)) { (x) = (max); }      \
    else if ((x) < (min)) { (x) = (min); } \
} while (0U)

/* Private function prototypes -----------------------------------------------*/

static float Fast_InverseSqrt(float x);
static void  QuaternionEKF_A_Update(KalmanFilter_Info_TypeDef *KF);
static void  QuaternionEKF_H_Update(KalmanFilter_Info_TypeDef *KF);
static bool  QuaternionEKF_ChiSqrtTest(KalmanFilter_Info_TypeDef *KF);
static void  QuaternionEKF_xhat_Update(KalmanFilter_Info_TypeDef *KF);

/* Global variables ----------------------------------------------------------*/

Quaternion_Info_Typedef Quaternion_Info;

/* Public functions ----------------------------------------------------------*/

/**
  * @brief  初始化四元数 EKF 滤波器
  * @param  Quat: 四元数 EKF 结构体
  * @param  Process_Noise1: 四元数过程噪声
  * @param  Process_Noise2: 陀螺仪零偏过程噪声
  * @param  Measure_Noise: 加速度计测量噪声
  * @param  QuaternionEKF_A_Data: 状态转移矩阵初值
  * @param  QuaternionEKF_P_Data: 协方差矩阵初值
  * @retval 无
  */
void QuaternionEKF_Init(Quaternion_Info_Typedef *Quat, float Process_Noise1, float Process_Noise2,
                        float Measure_Noise, float *QuaternionEKF_A_Data, float *QuaternionEKF_P_Data)
{
    Quat->Q1 = Process_Noise1;
    Quat->Q2 = Process_Noise2;
    Quat->R  = Measure_Noise;

    Quat->QuaternionEKF_A_Data = QuaternionEKF_A_Data;
    Quat->QuaternionEKF_P_Data = QuaternionEKF_P_Data;

    /* 初始化 6 维状态向量、0 维控制、3 维测量 */
    Kalman_Filter_Init(&Quat->QuaternionEKF, 6, 0, 3);

    Quat->QuaternionEKF.ChiSquareTest.TestFlag                = false;
    Quat->QuaternionEKF.ChiSquareTest.Result                  = false;
    Quat->QuaternionEKF.ChiSquareTest.ChiSquareTestThresholds = 1e-8f;
    Quat->QuaternionEKF.ChiSquareTest.ChiSquareCnt            = 0;

    /* 初始四元数：无旋转 */
    Quat->QuaternionEKF.Data.Xhat[0] = 1.0f;
    Quat->QuaternionEKF.Data.Xhat[1] = 0.0f;
    Quat->QuaternionEKF.Data.Xhat[2] = 0.0f;
    Quat->QuaternionEKF.Data.Xhat[3] = 0.0f;

    /* 注册用户自定义回调，替换 EKF 各步骤 */
    Quat->QuaternionEKF.User_Function1 = QuaternionEKF_A_Update;
    Quat->QuaternionEKF.User_Function2 = QuaternionEKF_H_Update;
    Quat->QuaternionEKF.User_Function3 = QuaternionEKF_xhat_Update;

    /* 跳过标准卡尔曼增益和后验估计步骤，由 User_Function3 自定义实现 */
    Quat->QuaternionEKF.SkipStep3 = true;
    Quat->QuaternionEKF.SkipStep4 = true;

    memcpy(Quat->QuaternionEKF.Data.A, Quat->QuaternionEKF_A_Data,
           Quat->QuaternionEKF.sizeof_float * Quat->QuaternionEKF.Xhat_Size * Quat->QuaternionEKF.Xhat_Size);
    memcpy(Quat->QuaternionEKF.Data.P, Quat->QuaternionEKF_P_Data,
           Quat->QuaternionEKF.sizeof_float * Quat->QuaternionEKF.Xhat_Size * Quat->QuaternionEKF.Xhat_Size);
}

/**
  * @brief  更新四元数 EKF，融合陀螺仪和加速度计数据
  * @param  Quat: 四元数 EKF 结构体
  * @param  Gyro[3]: 陀螺仪三轴角速度（rad/s）
  * @param  Accel[3]: 加速度计三轴加速度（m/s^2）
  * @param  dt: 更新周期（秒）
  * @retval 无
  * @note   状态向量: [q0, q1, q2, q3, bias_x, bias_y]
  *         测量向量: [ax_norm, ay_norm, az_norm]
  */
void QuaternionEKF_Update(Quaternion_Info_Typedef *Quat, float Gyro[3], float Accel[3], float dt)
{
    /* 更新计算周期 */
    Quat->QuaternionEKF.dt = dt;

    /* 陀螺仪去零偏 */
    Quat->Gyro[0] = Gyro[0] - Quat->Deviate[0];
    Quat->Gyro[1] = Gyro[1] - Quat->Deviate[1];
    Quat->Gyro[2] = Gyro[2] - Quat->Deviate[2];

    Quat->GyroInvNorm = Fast_InverseSqrt(Quat->Gyro[0] * Quat->Gyro[0]
                                       + Quat->Gyro[1] * Quat->Gyro[1]
                                       + Quat->Gyro[2] * Quat->Gyro[2]);

    /* 半陀螺积分量 = 0.5 * 角速度 * dt */
    Quat->Half_Gyro_dt[0] = 0.5f * Quat->Gyro[0] * Quat->QuaternionEKF.dt;
    Quat->Half_Gyro_dt[1] = 0.5f * Quat->Gyro[1] * Quat->QuaternionEKF.dt;
    Quat->Half_Gyro_dt[2] = 0.5f * Quat->Gyro[2] * Quat->QuaternionEKF.dt;

    /*
     * 状态转移矩阵 A = ∂f/∂x（Jacobian）
     *  A =
     *  [  1,        -hgx*dt,   -hgy*dt,   -hgz*dt,   0,          0         ]
     *  [  hgx*dt,    1,         hgz*dt,   -hgy*dt,   0,          0         ]
     *  [  hgy*dt,   -hgz*dt,    1,         hgx*dt,   0,          0         ]
     *  [  hgz*dt,    hgy*dt,   -hgx*dt,    1,        0,          0         ]
     *  [  0,         0,         0,         0,        1,          0         ]
     *  [  0,         0,         0,         0,        0,          1         ]
     *  (6x6 矩阵，行主序，索引号为 0-based)
     */
    memcpy(Quat->QuaternionEKF.Data.A, Quat->QuaternionEKF_A_Data,
           Quat->QuaternionEKF.sizeof_float * Quat->QuaternionEKF.Xhat_Size * Quat->QuaternionEKF.Xhat_Size);

    Quat->QuaternionEKF.Data.A[1]  = -Quat->Half_Gyro_dt[0];
    Quat->QuaternionEKF.Data.A[2]  = -Quat->Half_Gyro_dt[1];
    Quat->QuaternionEKF.Data.A[3]  = -Quat->Half_Gyro_dt[2];

    Quat->QuaternionEKF.Data.A[6]  =  Quat->Half_Gyro_dt[0];
    Quat->QuaternionEKF.Data.A[8]  =  Quat->Half_Gyro_dt[2];
    Quat->QuaternionEKF.Data.A[9]  = -Quat->Half_Gyro_dt[1];

    Quat->QuaternionEKF.Data.A[12] =  Quat->Half_Gyro_dt[1];
    Quat->QuaternionEKF.Data.A[13] = -Quat->Half_Gyro_dt[2];
    Quat->QuaternionEKF.Data.A[15] =  Quat->Half_Gyro_dt[0];

    Quat->QuaternionEKF.Data.A[18] =  Quat->Half_Gyro_dt[2];
    Quat->QuaternionEKF.Data.A[19] =  Quat->Half_Gyro_dt[1];
    Quat->QuaternionEKF.Data.A[20] = -Quat->Half_Gyro_dt[0];

    memcpy(Quat->Accel, Accel, sizeof(Quat->Accel));

    /* 归一化加速度计测量值 */
    Quat->AccelInvNorm = Fast_InverseSqrt(Quat->Accel[0] * Quat->Accel[0]
                                        + Quat->Accel[1] * Quat->Accel[1]
                                        + Quat->Accel[2] * Quat->Accel[2]);

    Quat->QuaternionEKF.MeasuredVector[0] = Quat->Accel[0] * Quat->AccelInvNorm;
    Quat->QuaternionEKF.MeasuredVector[1] = Quat->Accel[1] * Quat->AccelInvNorm;
    Quat->QuaternionEKF.MeasuredVector[2] = Quat->Accel[2] * Quat->AccelInvNorm;

    /* 卡方检验条件：陀螺仪运动不大 且 加速度计模长接近重力 */
    if (1.0f / Quat->GyroInvNorm < 0.3f
        && 1.0f / Quat->AccelInvNorm > (GravityAccel - 0.5f)
        && 1.0f / Quat->AccelInvNorm < (GravityAccel + 0.5f))
    {
        Quat->QuaternionEKF.ChiSquareTest.TestFlag = true;
    }
    else
    {
        Quat->QuaternionEKF.ChiSquareTest.TestFlag = false;
    }

    /* 更新过程噪声协方差矩阵 Q 和测量噪声协方差矩阵 R */
    Quat->QuaternionEKF.Data.Q[0]  = Quat->Q1 * Quat->QuaternionEKF.dt;
    Quat->QuaternionEKF.Data.Q[7]  = Quat->Q1 * Quat->QuaternionEKF.dt;
    Quat->QuaternionEKF.Data.Q[14] = Quat->Q1 * Quat->QuaternionEKF.dt;
    Quat->QuaternionEKF.Data.Q[21] = Quat->Q1 * Quat->QuaternionEKF.dt;
    Quat->QuaternionEKF.Data.Q[28] = Quat->Q2 * Quat->QuaternionEKF.dt;
    Quat->QuaternionEKF.Data.Q[35] = Quat->Q2 * Quat->QuaternionEKF.dt;
    Quat->QuaternionEKF.Data.R[0]  = Quat->R;
    Quat->QuaternionEKF.Data.R[4]  = Quat->R;
    Quat->QuaternionEKF.Data.R[8]  = Quat->R;

    /* 运行卡尔曼滤波更新 */
    Kalman_Filter_Update(&Quat->QuaternionEKF);

    /* 提取滤波后的四元数和陀螺仪零偏 */
    Quat->quat[0]    = Quat->QuaternionEKF.Output[0];
    Quat->quat[1]    = Quat->QuaternionEKF.Output[1];
    Quat->quat[2]    = Quat->QuaternionEKF.Output[2];
    Quat->quat[3]    = Quat->QuaternionEKF.Output[3];
    Quat->Deviate[0] = Quat->QuaternionEKF.Output[4];
    Quat->Deviate[1] = Quat->QuaternionEKF.Output[5];
    Quat->Deviate[2] = 0.0f;

    /* 四元数转欧拉角（弧度） */
    /* Roll:  atan2(2*(q0*q3 + q1*q2), 1 - 2*(q2^2 + q3^2)) */
    Quat->EulerAngle[0] = atan2f(2.0f * (Quat->quat[0] * Quat->quat[3] + Quat->quat[1] * Quat->quat[2]),
                                 1.0f - 2.0f * (Quat->quat[2] * Quat->quat[2] + Quat->quat[3] * Quat->quat[3]));
    /* Pitch: asin(2*(q0*q2 - q1*q3)) */
    Quat->EulerAngle[1] = asinf(2.0f * (Quat->quat[0] * Quat->quat[2]) - 2.0f * (Quat->quat[1] * Quat->quat[3]));
    /* Yaw:   atan2(2*(q0*q1 + q2*q3), 1 - 2*(q1^2 + q2^2)) */
    Quat->EulerAngle[2] = atan2f(2.0f * (Quat->quat[0] * Quat->quat[1] + Quat->quat[2] * Quat->quat[3]),
                                 1.0f - 2.0f * (Quat->quat[1] * Quat->quat[1] + Quat->quat[2] * Quat->quat[2]));
}

/* Private functions ---------------------------------------------------------*/

/**
  * @brief  EKF User_Function1：归一化四元数并更新状态转移矩阵 A
  * @note   在 Kalman_Filter_Xhatminus_Update 之前调用
  */
static void QuaternionEKF_A_Update(KalmanFilter_Info_TypeDef *KF)
{
    /* 归一化四元数 */
    memset(KF->Data.Cache_Vector[0], 0, KF->sizeof_float * KF->Xhat_Size);
    KF->Data.Cache_Vector[0][0] = Fast_InverseSqrt(KF->Data.Xhatminus[0] * KF->Data.Xhatminus[0]
                                                 + KF->Data.Xhatminus[1] * KF->Data.Xhatminus[1]
                                                 + KF->Data.Xhatminus[2] * KF->Data.Xhatminus[2]
                                                 + KF->Data.Xhatminus[3] * KF->Data.Xhatminus[3]);

    KF->Data.Xhatminus[0] *= KF->Data.Cache_Vector[0][0];
    KF->Data.Xhatminus[1] *= KF->Data.Cache_Vector[0][0];
    KF->Data.Xhatminus[2] *= KF->Data.Cache_Vector[0][0];
    KF->Data.Xhatminus[3] *= KF->Data.Cache_Vector[0][0];

    /* 更新 A 矩阵中与四元数相关的偏导数项 */
    KF->Data.A[4]  =  0.5f * KF->Data.Xhatminus[1] * KF->dt;
    KF->Data.A[5]  =  0.5f * KF->Data.Xhatminus[2] * KF->dt;
    KF->Data.A[10] = -0.5f * KF->Data.Xhatminus[0] * KF->dt;
    KF->Data.A[11] =  0.5f * KF->Data.Xhatminus[3] * KF->dt;
    KF->Data.A[16] = -0.5f * KF->Data.Xhatminus[3] * KF->dt;
    KF->Data.A[17] = -0.5f * KF->Data.Xhatminus[0] * KF->dt;
    KF->Data.A[22] =  0.5f * KF->Data.Xhatminus[2] * KF->dt;
    KF->Data.A[23] = -0.5f * KF->Data.Xhatminus[1] * KF->dt;

    /* 限制 P 矩阵范围，防止发散 */
    VAL_LIMIT(KF->Data.P[28], -10000, 10000);
    VAL_LIMIT(KF->Data.P[35], -10000, 10000);
}

/**
  * @brief  EKF User_Function2：设置测量矩阵 H（Jacobian of h(x)）
  * @note   重力向量对四元数的偏导数
  *         H = ∂h/∂x = ∂[gx, gy, gz] / ∂[q0,q1,q2,q3,bias_x,bias_y]
  */
static void QuaternionEKF_H_Update(KalmanFilter_Info_TypeDef *KF)
{
    memset(KF->Data.H, 0, KF->sizeof_float * KF->Z_Size * KF->Xhat_Size);

    KF->Data.H[0]  = -2.0f * KF->Data.Xhatminus[2];
    KF->Data.H[1]  =  2.0f * KF->Data.Xhatminus[3];
    KF->Data.H[2]  = -2.0f * KF->Data.Xhatminus[0];
    KF->Data.H[3]  =  2.0f * KF->Data.Xhatminus[1];

    KF->Data.H[6]  =  2.0f * KF->Data.Xhatminus[1];
    KF->Data.H[7]  =  2.0f * KF->Data.Xhatminus[0];
    KF->Data.H[8]  =  2.0f * KF->Data.Xhatminus[3];
    KF->Data.H[9]  =  2.0f * KF->Data.Xhatminus[2];

    KF->Data.H[12] =  2.0f * KF->Data.Xhatminus[0];
    KF->Data.H[13] = -2.0f * KF->Data.Xhatminus[1];
    KF->Data.H[14] = -2.0f * KF->Data.Xhatminus[2];
    KF->Data.H[15] =  2.0f * KF->Data.Xhatminus[3];
}

/**
  * @brief  卡方检验，检测测量异常
  * @param  KF: 卡尔曼滤波器结构体
  * @retval true: 测量异常，跳过 P 更新 / false: 测量正常
  */
static bool QuaternionEKF_ChiSqrtTest(KalmanFilter_Info_TypeDef *KF)
{
    /* Cache_Matrix[0] = inverse(H·Pminus·HT + R) · (z(k) - h(Xhatminus)) */
    KF->Mat.Cache_Matrix[0].numRows = KF->Mat.Cache_Matrix[1].numRows;
    KF->Mat.Cache_Matrix[0].numCols = 1;
    KF->MatStatus = Matrix_Multiply(&KF->Mat.Cache_Matrix[1], &KF->Mat.Cache_Vector[1], &KF->Mat.Cache_Matrix[0]);

    /* Cache_Vector[0] = (z(k) - h(Xhatminus))^T */
    KF->Mat.Cache_Vector[0].numRows = 1;
    KF->Mat.Cache_Vector[0].numCols = KF->Mat.Cache_Matrix[1].numRows;
    KF->MatStatus = Matrix_Transpose(&KF->Mat.Cache_Matrix[1], &KF->Mat.Cache_Vector[0]);

    /* ChiSquare = (z - h)^T · inverse(H·P·HT + R) · (z - h) */
    KF->MatStatus = Matrix_Multiply(&KF->Mat.Cache_Vector[0], &KF->Mat.Cache_Matrix[0],
                                     &KF->ChiSquareTest.ChiSquare_Matrix);

    if (KF->ChiSquareTest.ChiSquare_Data[0] < 0.5f * KF->ChiSquareTest.ChiSquareTestThresholds)
    {
        KF->ChiSquareTest.Result = true;
    }

    if (KF->ChiSquareTest.ChiSquare_Data[0] > KF->ChiSquareTest.ChiSquareTestThresholds
        && KF->ChiSquareTest.Result)
    {
        if (KF->ChiSquareTest.TestFlag)
        {
            KF->ChiSquareTest.ChiSquareCnt++;
        }
        else
        {
            KF->ChiSquareTest.ChiSquareCnt = 0;
        }

        if (KF->ChiSquareTest.ChiSquareCnt > 50)
        {
            KF->ChiSquareTest.Result = false;
            KF->SkipStep5 = false;  /* 恢复正常 P 更新 */
        }
        else
        {
            /* 测量异常，直接使用预测值，跳过 P 更新 */
            memcpy(KF->Data.Xhat, KF->Data.Xhatminus, KF->sizeof_float * KF->Xhat_Size);
            memcpy(KF->Data.P, KF->Data.Pminus, KF->sizeof_float * KF->Xhat_Size * KF->Xhat_Size);

            KF->SkipStep5 = true;
            return true;
        }
    }
    else
    {
        /* rk 越小，增益越大；根据卡方值缩放增益 */
        if (KF->ChiSquareTest.ChiSquare_Data[0] > 0.1f * KF->ChiSquareTest.ChiSquareTestThresholds
            && KF->ChiSquareTest.Result)
        {
            KF->Data.Cache_Vector[0][0] = (KF->ChiSquareTest.ChiSquareTestThresholds - KF->ChiSquareTest.ChiSquare_Data[0])
                                        / (0.9f * KF->ChiSquareTest.ChiSquareTestThresholds);
        }
        else
        {
            KF->Data.Cache_Vector[0][0] = 1.0f;
        }

        KF->ChiSquareTest.ChiSquareCnt = 0;
        KF->SkipStep5 = false;
    }
    return false;
}

/**
  * @brief  EKF User_Function3：自定义卡尔曼增益 + 后验估计更新
  * @note   替代标准 K_Update 和 Xhat_Update 两步
  */
static void QuaternionEKF_xhat_Update(KalmanFilter_Info_TypeDef *KF)
{
    /* HT = H 的转置 */
    KF->MatStatus = Matrix_Transpose(&KF->Mat.H, &KF->Mat.HT);

    /* Cache_Matrix[0] = H·Pminus */
    KF->Mat.Cache_Matrix[0].numRows = KF->Mat.H.numRows;
    KF->Mat.Cache_Matrix[0].numCols = KF->Mat.Pminus.numCols;
    KF->MatStatus = Matrix_Multiply(&KF->Mat.H, &KF->Mat.Pminus, &KF->Mat.Cache_Matrix[0]);

    /* Cache_Matrix[1] = H·Pminus·HT */
    KF->Mat.Cache_Matrix[1].numRows = KF->Mat.Cache_Matrix[0].numRows;
    KF->Mat.Cache_Matrix[1].numCols = KF->Mat.HT.numCols;
    KF->MatStatus = Matrix_Multiply(&KF->Mat.Cache_Matrix[0], &KF->Mat.HT, &KF->Mat.Cache_Matrix[1]);

    /* K_denominator = H·Pminus·HT + R */
    KF->Mat.K_denominator.numRows = KF->Mat.R.numRows;
    KF->Mat.K_denominator.numCols = KF->Mat.R.numCols;
    KF->MatStatus = Matrix_Add(&KF->Mat.Cache_Matrix[1], &KF->Mat.R, &KF->Mat.K_denominator);

    /* Cache_Matrix[1] = inverse(H·Pminus·HT + R) */
    KF->MatStatus = Matrix_Inverse(&KF->Mat.K_denominator, &KF->Mat.Cache_Matrix[1]);

    /* h(Xhatminus)：根据四元数计算预测重力方向 */
    KF->Mat.Cache_Vector[0].numRows  = KF->Mat.H.numRows;
    KF->Mat.Cache_Vector[0].numCols  = 1;
    KF->Data.Cache_Vector[0][0] =  2.0f * (KF->Data.Xhatminus[1] * KF->Data.Xhatminus[3]
                                         - KF->Data.Xhatminus[0] * KF->Data.Xhatminus[2]);
    KF->Data.Cache_Vector[0][1] =  2.0f * (KF->Data.Xhatminus[0] * KF->Data.Xhatminus[1]
                                         + KF->Data.Xhatminus[2] * KF->Data.Xhatminus[3]);
    KF->Data.Cache_Vector[0][2] =  KF->Data.Xhatminus[0] * KF->Data.Xhatminus[0]
                                 - KF->Data.Xhatminus[1] * KF->Data.Xhatminus[1]
                                 - KF->Data.Xhatminus[2] * KF->Data.Xhatminus[2]
                                 + KF->Data.Xhatminus[3] * KF->Data.Xhatminus[3];

    /* 计算三轴方向余弦角（用于自适应增益） */
    float OrientationCosine[3];
    for (uint8_t i = 0; i < 3; i++)
    {
        OrientationCosine[i] = acosf(fabsf(KF->Data.Cache_Vector[0][i]));
    }

    /* Cache_Vector[1] = z(k) - h(Xhatminus) */
    KF->Mat.Cache_Vector[1].numRows = KF->Mat.Z.numRows;
    KF->Mat.Cache_Vector[1].numCols = 1;
    KF->MatStatus = Matrix_Subtract(&KF->Mat.Z, &KF->Mat.Cache_Vector[0], &KF->Mat.Cache_Vector[1]);

    /* 卡方检验，检测并处理异常测量 */
    if (QuaternionEKF_ChiSqrtTest(KF) == true)
    {
        return;
    }

    /* Cache_Matrix[0] = Pminus·HT */
    KF->Mat.Cache_Matrix[0].numRows = KF->Mat.Pminus.numRows;
    KF->Mat.Cache_Matrix[0].numCols = KF->Mat.HT.numCols;
    KF->MatStatus = Matrix_Multiply(&KF->Mat.Pminus, &KF->Mat.HT, &KF->Mat.Cache_Matrix[0]);

    /* K = Pminus·HT / (H·Pminus·HT + R) */
    KF->MatStatus = Matrix_Multiply(&KF->Mat.Cache_Matrix[0], &KF->Mat.Cache_Matrix[1], &KF->Mat.K);

    /* 根据卡方值缩放卡尔曼增益（rk 越小增益越大） */
    for (uint8_t i = 0; i < KF->Mat.K.numCols * KF->Mat.K.numRows; i++)
    {
        KF->Data.K[i] *= KF->Data.Cache_Vector[0][0];
    }

    /*
     * 自适应增益——根据姿态角余弦值调整陀螺仪零偏相关增益
     * K =
     *   [  0,  1,  2,
     *      3,  4,  5,
     *      6,  7,  8,
     *      9, 10, 11,
     *     12, 13, 14,
     *     15, 16, 17 ]
     *  gain 缩放: K[12..17] *= cos(axis) / (PI/2)
     */
    for (uint8_t i = 4; i < 6; i++)
    {
        for (uint8_t j = 0; j < 3; j++)
        {
            KF->Data.K[i * 3 + j] *= OrientationCosine[i - 4] / 1.5707963f; /* PI/2 */
        }
    }

    /* Cache_Vector[0] = K · (z - H·Xhatminus) */
    KF->Mat.Cache_Vector[0].numRows = KF->Mat.K.numRows;
    KF->Mat.Cache_Vector[0].numCols = 1;
    KF->MatStatus = Matrix_Multiply(&KF->Mat.K, &KF->Mat.Cache_Vector[1], &KF->Mat.Cache_Vector[0]);

    /* 限制偏差修正量 */
    if (KF->ChiSquareTest.Result)
    {
        VAL_LIMIT(KF->Data.Cache_Vector[0][4], -1e-2f * KF->dt, 1e-2f * KF->dt);
        VAL_LIMIT(KF->Data.Cache_Vector[0][5], -1e-2f * KF->dt, 1e-2f * KF->dt);
    }
    KF->Data.Cache_Vector[0][3] = 0;

    /* Xhat = Xhatminus + K·(z - H·Xhatminus) */
    KF->MatStatus = Matrix_Add(&KF->Mat.Xhatminus, &KF->Mat.Cache_Vector[0], &KF->Mat.Xhat);
}

/**
  * @brief  快速平方根倒数（Quake III 算法）
  * @param  x: 输入值
  * @retval 1/sqrt(x) 的近似值
  */
static float Fast_InverseSqrt(float x)
{
    float halfx = 0.5f * x;
    float y = x;
    long i = *(long *)&y;

    i = 0x5f375a86 - (i >> 1);
    y = *(float *)&i;
    y = y * (1.5f - (halfx * y * y));
    return y;
}
