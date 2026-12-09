/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : Quaternion.h
  * @brief          : 四元数 EKF 姿态解算模块
  ******************************************************************************
  * @attention      : 依赖 Kalman_Filter 模块和 CMSIS-DSP
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef ALGORITHM_QUATERNION_H
#define ALGORITHM_QUATERNION_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stdint.h"
#include "stdbool.h"
#include "Kalman_Filter.h"

/* Exported types ------------------------------------------------------------*/

/**
  * @brief 四元数 EKF 信息结构体
  * @note  状态向量 (6 维): [q0, q1, q2, q3, bias_x, bias_y]
  *        测量向量 (3 维): [ax_norm, ay_norm, az_norm]
  */
typedef struct
{
    bool Init;  /**< 初始化完成标志 */

    float quat[4];             /* 四元数 [q0, q1, q2, q3]                     */
    float Deviate[3];          /* 陀螺仪零偏估计 [bias_x, bias_y, 0]          */

    float Q1, Q2, R;           /* 过程噪声 Q1/Q2 和 测量噪声 R                */

    float *QuaternionEKF_A_Data; /* 状态转移矩阵 A 用户配置数据                */
    float *QuaternionEKF_P_Data; /* 后验协方差矩阵 P 用户配置数据              */
    KalmanFilter_Info_TypeDef QuaternionEKF; /* 扩展卡尔曼滤波器实例          */

    float Accel[3];            /* 加速度计三轴测量值（m/s^2）                  */
    float Gyro[3];             /* 陀螺仪三轴测量值（rad/s）                    */
    float AccelInvNorm;        /* 加速度计向量范数的倒数                       */
    float GyroInvNorm;         /* 陀螺仪向量范数的倒数                         */
    float Half_Gyro_dt[3];     /* 半陀螺积分量 = 0.5 * gyro * dt              */
    float EulerAngle[3];       /* 欧拉角（弧度）Roll / Pitch / Yaw            */
} Quaternion_Info_Typedef;

/* Exported variables --------------------------------------------------------*/

extern Quaternion_Info_Typedef Quaternion_Info;

/* Exported functions prototypes ---------------------------------------------*/

extern void QuaternionEKF_Init(Quaternion_Info_Typedef *Quat,
                               float Process_Noise1, float Process_Noise2,
                               float Measure_Noise,
                               float *QuaternionEKF_A_Data,
                               float *QuaternionEKF_P_Data);

extern void QuaternionEKF_Update(Quaternion_Info_Typedef *Quat,
                                 float Gyro[3], float Accel[3], float dt);

#ifdef __cplusplus
}
#endif

#endif /* ALGORITHM_QUATERNION_H */
