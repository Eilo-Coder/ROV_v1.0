/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : Kalman_Filter.h
  * @brief          : 通用线性卡尔曼滤波器模块（CMSIS-DSP 矩阵运算）
  ******************************************************************************
  * @attention      : 依赖 arm_math.h (CMSIS-DSP) 和 Config.h
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef ALGORITHM_KALMAN_FILTER_H
#define ALGORITHM_KALMAN_FILTER_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stdint.h"
#include "arm_math.h"
#include "Config.h"

/* 内存分配宏：本模块统一使用 User_malloc，可在包含本头文件前自行定义来替换 */
#ifndef User_malloc
#ifdef _CMSIS_OS_H
#define User_malloc pvPortMalloc  /**< 内存分配函数别名 */
#else
#define User_malloc malloc  /**< 内存分配函数别名 */
#endif
#endif

/**
 * @brief 矩阵运算宏定义，映射 CMSIS-DSP 浮点矩阵函数
 */
#define Matrix             arm_matrix_instance_f32  /**< 单精度矩阵类型别名 */
#define Matrix_64          arm_matrix_instance_f64  /**< 双精度矩阵类型别名 */
#define Matrix_Init        arm_mat_init_f32  /**< 矩阵初始化函数别名 */
#define Matrix_Add         arm_mat_add_f32  /**< 矩阵加法函数别名 */
#define Matrix_Subtract    arm_mat_sub_f32  /**< 矩阵减法函数别名 */
#define Matrix_Multiply    arm_mat_mult_f32  /**< 矩阵乘法函数别名 */
#define Matrix_Transpose   arm_mat_trans_f32  /**< 矩阵转置函数别名 */
#define Matrix_Inverse     arm_mat_inverse_f32  /**< 单精度矩阵求逆函数别名 */
#define Matrix_Inverse_64  arm_mat_inverse_f64  /**< 双精度矩阵求逆函数别名 */

/* 导出类型 ------------------------------------------------------------*/
/**
 * @brief 卡方检验信息结构体定义
 */
typedef struct
{
  bool TestFlag;    /*!< 使能/失能标志 */
  Matrix ChiSquare_Matrix;   /*!< 卡方检验矩阵 */
  float ChiSquare_Data[1];    /*!< 卡方检验矩阵数据 */
  float ChiSquareTestThresholds;    /*!< 卡方检验阈值 */
  uint8_t ChiSquareCnt;   /*!< 卡方检验计数 */
  bool Result;   /*!< 卡方检验结果 */
}ChiSquareTest_Typedef;

typedef struct KF_Info_TypeDef
{
  uint16_t sizeof_float, sizeof_double; /*!< float/double 类型字节大小 */

  uint8_t Xhat_Size;   /*!< 状态向量维度 */
  uint8_t U_Size;      /*!< 控制向量维度 */
  uint8_t Z_Size;      /*!< 测量向量维度 */

  float dt;   /*!< 更新周期 */
  float *MeasuredVector; /*!< 外部测量向量指针 */
  float *ControlVector;  /*!< 外部控制向量指针 */

  ChiSquareTest_Typedef ChiSquareTest;  /*!< 卡方检验 */

  /**
   * @brief 浮点矩阵实例结构体，封装 CMSIS-DSP 矩阵实例
   */
  struct
  {
    Matrix Xhat;              /*!< 后验估计矩阵 */
    Matrix Xhatminus;         /*!< 先验估计矩阵 */
    Matrix U;                 /*!< 控制向量 */
    Matrix Z;                 /*!< 测量向量 */
    Matrix B;                 /*!< 控制矩阵 */
    Matrix A,AT;              /*!< 状态转移矩阵 */
    Matrix H,HT;              /*!< 测量矩阵 */
    Matrix P;                 /*!< 后验协方差矩阵 */
    Matrix Pminus;            /*!< 先验协方差矩阵 */
    Matrix Q;                 /*!< 过程噪声协方差矩阵 */
    Matrix R;                 /*!< 测量噪声协方差矩阵 */
    Matrix K;                 /*!< 卡尔曼增益矩阵 */
    Matrix K_denominator;     /*!< K 分母矩阵 (K_denominator = H Pminus HT + R) */
    Matrix Cache_Matrix[2];   /*!< 计算缓存矩阵 */
    Matrix Cache_Vector[2];   /*!< 计算缓存向量 */
  }Mat;

  arm_status MatStatus;   /*!< 矩阵运算错误状态 */

  /**
   * @brief 浮点矩阵数据指针实例结构体
   */
  struct
  {
    float *Xhat,*Xhatminus;   /*!< 后验/先验估计矩阵内存指针 */
    float *U;                 /*!< 控制向量内存指针 */
    float *Z;                 /*!< 测量向量内存指针 */
    float *B;                 /*!< 控制矩阵内存指针 */
    float *A,*AT;             /*!< 状态转移矩阵内存指针 */
    float *H,*HT;             /*!< 测量矩阵内存指针 */
    float *P;                 /*!< 后验协方差矩阵内存指针 */
    float *Pminus;            /*!< 先验协方差矩阵内存指针 */
    float *Q;                 /*!< 过程噪声协方差矩阵内存指针 */
    float *R;                 /*!< 测量噪声协方差矩阵内存指针 */
    float *K;                 /*!< 卡尔曼增益矩阵内存指针 */
    float *K_denominator;     /*!< K 分母矩阵内存指针 */
    float *Cache_Matrix[2];   /*!< 计算缓存矩阵内存指针 */
    float *Cache_Vector[2];   /*!< 计算缓存向量内存指针 */
  }Data;

  uint8_t SkipStep1 : 1;  /*!< 跳过卡尔曼滤波器更新第一步的标志 */
  uint8_t SkipStep2 : 1;  /*!< 跳过卡尔曼滤波器更新第二步的标志 */
  uint8_t SkipStep3 : 1;  /*!< 跳过卡尔曼滤波器更新第三步的标志 */
  uint8_t SkipStep4 : 1;  /*!< 跳过卡尔曼滤波器更新第四步的标志 */
  uint8_t SkipStep5 : 1;  /*!< 跳过卡尔曼滤波器更新第五步的标志 */
  uint8_t reserve   : 3;  /*!< 保留位 */

  /**
   * @brief 用户自定义回调函数，可替换卡尔曼滤波器更新的任意步骤
   */
  void (*User_Function0)(struct KF_Info_TypeDef *KF);
  void (*User_Function1)(struct KF_Info_TypeDef *KF);
  void (*User_Function2)(struct KF_Info_TypeDef *KF);
  void (*User_Function3)(struct KF_Info_TypeDef *KF);
  void (*User_Function4)(struct KF_Info_TypeDef *KF);
  void (*User_Function5)(struct KF_Info_TypeDef *KF);
  void (*User_Function6)(struct KF_Info_TypeDef *KF);

  float *Output;  /*!< 卡尔曼滤波器输出 */

}KalmanFilter_Info_TypeDef;

/* 导出函数原型 ---------------------------------------------*/
/**
  * @brief 根据 KalmanFilter_Info_TypeDef 中的指定参数初始化卡尔曼滤波器
  */
extern void Kalman_Filter_Init(KalmanFilter_Info_TypeDef *KF,uint8_t Xhat_Size,uint8_t U_Size,uint8_t Z_Size);
/**
  * @brief 根据 KalmanFilter_Info_TypeDef 中的指定参数更新卡尔曼滤波器
  */
extern float *Kalman_Filter_Update(KalmanFilter_Info_TypeDef *KF);

#endif /* ALGORITHM_KALMAN_FILTER_H */
