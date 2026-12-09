/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : RLS.h
  * @brief          : 递推最小二乘（RLS）自适应滤波器模块
  ******************************************************************************
  * @attention      : 核心公式 W(n) = W(n-1) + K(n)*E(n)
  *                   K(n) = P(n-1)*X(n) / (lambda + XT(n)*P(n-1)*X(n))
  *                   矩阵运算基于 CMSIS-DSP 库 arm_math.h（arm_matrix_instance_f32）
  *                   算法内部通过 malloc 动态分配，资源受限场景建议改用静态内存
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef ALGORITHM_RLS_H
#define ALGORITHM_RLS_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "Config.h"
#include "stdint.h"
#include "arm_math.h"

/**
 * @brief 矩阵运算宏定义，映射 CMSIS-DSP 库的单精度浮点矩阵接口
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

/**
 * @brief 递推最小二乘滤波器信息结构体
 *
 * 该结构体封装了 RLS 算法所需的全部状态矩阵、数据缓冲区及尺寸信息。
 * Mat 成员为 arm_matrix_instance_f32 矩阵实例（描述矩阵维度与数据指针），
 * Data 成员为实际浮点数据缓冲区指针。Mat 和 Data 成对存在，一一对应。
 *
 * 变量含义：
 * - W: 滤波器权系数向量（待估计参数）
 * - X/XT: 输入信号向量及其转置
 * - P: 逆自相关矩阵（协方差矩阵的近似逆）
 * - K: 增益向量
 * - K_Numerator/K_Denominator: 增益计算的分子/分母中间矩阵
 * - E: 先验估计误差
 * - Y: 期望响应（参考信号）
 * - U: 滤波器输出
 * - Lamda: 遗忘因子，取值范围 (0, 1]，越小则越"遗忘"历史数据
 * - Cache_Matrix[2]: 中间计算缓存矩阵
 * - Output: 更新后的权系数输出
 */
typedef struct
{

  uint8_t sizeof_float;       /**< float 类型字节数 */

  uint8_t X_Size;             /**< 输入信号向量维度 */
  uint8_t Y_Size;             /**< 输出/期望信号向量维度 */
  uint8_t P_Size;             /**< 逆自相关矩阵 P 的维度 */
  float Lamda;                /**< 遗忘因子（0 < Lamda <= 1） */

  /**
   * @brief 矩阵实例集合
   */
  struct
  {
    Matrix X;                 /**< 输入信号向量矩阵 */
    Matrix XT;                /**< 输入信号向量转置矩阵 */
    Matrix Lamda;             /**< 遗忘因子矩阵（1x1） */
    Matrix E;                 /**< 先验估计误差矩阵 */
    Matrix Z;                 /**< 预留矩阵 */
    Matrix K;                 /**< 增益向量矩阵 */
    Matrix W;                 /**< 权系数矩阵 */
    Matrix P;                 /**< 逆自相关矩阵 */
    Matrix Y;                 /**< 期望响应矩阵 */
    Matrix U;                 /**< 滤波器输出矩阵 */
    Matrix K_Numerator;       /**< 增益计算分子矩阵 */
    Matrix K_Denominator;     /**< 增益计算分母矩阵 */
    Matrix Cache_Matrix[2];   /**< 中间计算缓存矩阵 */
    Matrix Cache_Vector[2];   /**< 中间计算缓存向量 */
    Matrix Output;            /**< 权系数更新输出矩阵 */
  }Mat;

  arm_status MatStatus;       /**< 矩阵运算状态返回值 */

  /**
   * @brief 浮点数据缓冲区集合
   */
  struct
  {
    float *X;                 /**< 输入信号数据缓冲区 */
    float *XT;                /**< 输入信号转置数据缓冲区 */
    float *Lamda;             /**< 遗忘因子数据缓冲区 */
    float *E;                 /**< 误差数据缓冲区 */
    float *Z;                 /**< 预留数据缓冲区 */
    float *K;                 /**< 增益数据缓冲区 */
    float *W;                 /**< 权系数数据缓冲区 */
    float *Y;                 /**< 期望响应数据缓冲区 */
    float *U;                 /**< 滤波器输出数据缓冲区 */
    float *P;                 /**< 逆自相关矩阵数据缓冲区 */
    float *K_Numerator;       /**< 增益分子数据缓冲区 */
    float *K_Denominator;     /**< 增益分母数据缓冲区 */
    float *Cache_Matrix[2];   /**< 缓存矩阵数据缓冲区 */
    float *Cache_Vector[2];   /**< 缓存向量数据缓冲区 */
    float *Output;            /**< 输出数据缓冲区 */

  }Data;

}Recursive_Least_Squares_Info_TypeDef;


extern Recursive_Least_Squares_Info_TypeDef Power_Control_RLS_Info;

/**
 * @brief RLS 滤波器初始化函数
 *
 * 根据指定的输入维度、P 矩阵维度和输出维度，为 RLS 滤波器结构体
 * 分配所需内存并初始化所有矩阵。初始化完成后各矩阵元素均为零。
 *
 * @param RLS    RLS 滤波器信息结构体指针
 * @param X_Size 输入信号向量维度（即权系数量）
 * @param P_Size 逆自相关矩阵维度（通常等于 X_Size）
 * @param Y_Size 期望响应向量维度
 */
extern void RLS_Init(Recursive_Least_Squares_Info_TypeDef *RLS, uint8_t X_Size, uint8_t P_Size, uint8_t Y_Size);

/**
 * @brief RLS 滤波器单步迭代更新函数
 *
 * 执行一次完整的 RLS 迭代，依次完成以下计算步骤：
 *   1. E(n) = Y(n) - U(n)                      — 计算先验估计误差
 *   2. K(n) = P(n-1)*X(n) / (lambda + XT(n)*P(n-1)*X(n))
 *                                                — 计算增益向量
 *   3. P(n) = (1/lambda)*(P(n-1) - K(n)*XT(n)*P(n-1))
 *                                                — 更新逆自相关矩阵
 *   4. W(n) = W(n-1) + K(n)*E(n)                — 更新权系数
 *
 * 调用此函数前，需先完成 RLS_Init() 初始化，并将 X, Y, Lamda 等
 * 输入数据写入对应的 Data 缓冲区。单次 Update 完成后再更新输入数据
 * 进行下一轮迭代。
 *
 * @param RLS RLS 滤波器信息结构体指针
 */
extern void RLS_Update(Recursive_Least_Squares_Info_TypeDef *RLS);

#ifdef __cplusplus
}
#endif

#endif /* ALGORITHM_RLS_H */
