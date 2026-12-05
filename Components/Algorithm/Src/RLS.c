/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : RLS.c
  * @brief          : 递推最小二乘（RLS）自适应滤波器实现
  ******************************************************************************
  * @attention      : 矩阵运算基于 CMSIS-DSP 库 arm_math.h（arm_matrix_instance_f32）
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "RLS.h"

/**
 * @brief RLS 滤波器初始化
 *
 * 根据指定的维度参数，为 RLS 结构体中的所有矩阵分配内存空间，
 * 并将各矩阵元素初始化为零。主要完成以下初始化工作：
 *   - 初始化 W（权系数向量），维度为 X_Size x 1
 *   - 初始化 X（输入信号向量），维度为 X_Size x 1
 *   - 初始化 XT（输入信号转置），维度为 1 x X_Size
 *   - 初始化 Lamda（遗忘因子），维度为 1 x 1
 *   - 初始化 P（逆自相关矩阵），维度为 P_Size x P_Size，通常为正定对称矩阵
 *   - 初始化 Y（期望响应向量），维度为 Y_Size x 1
 *   - 初始化 U（滤波器输出向量），维度为 Y_Size x 1
 *   - 初始化 E（估计误差向量），维度为 Y_Size x 1
 *   - 初始化 K_Numerator（增益分子矩阵），维度为 P_Size x P_Size
 *   - 初始化 K_Denominator（增益分母矩阵），维度为 1 x 1
 *   - 初始化 K（增益向量），维度为 X_Size x 1
 *   - 初始化 Cache_Matrix[2]（中间缓存矩阵），维度为 X_Size x X_Size
 *   - 初始化 Output（输出权系数向量），维度为 X_Size x 1
 *
 * @param RLS    RLS 滤波器信息结构体指针
 * @param X_Size 输入信号向量维度（权系数个数）
 * @param P_Size 逆自相关矩阵 P 的维度
 * @param Y_Size 期望响应向量维度
 */
void RLS_Init(Recursive_Least_Squares_Info_TypeDef *RLS, uint8_t X_Size, uint8_t P_Size, uint8_t Y_Size)
{


	 RLS->sizeof_float = sizeof(float);

   RLS->X_Size = X_Size;
	 RLS->P_Size = P_Size;
   RLS->Y_Size = Y_Size;

	 RLS->Data.W = (float *)malloc(RLS->sizeof_float * X_Size);
   memset(RLS->Data.W, 0, RLS->sizeof_float * X_Size);
   Matrix_Init(&RLS->Mat.W, X_Size, 1, (float *)RLS->Data.W);

   RLS->Data.X = (float *)malloc(RLS->sizeof_float * X_Size);
   memset(RLS->Data.X, 0, RLS->sizeof_float * X_Size);
   Matrix_Init(&RLS->Mat.X, X_Size, 1, (float *)RLS->Data.X);

	 RLS->Data.XT = (float *)malloc(RLS->sizeof_float * X_Size);
   memset(RLS->Data.XT, 0, RLS->sizeof_float * X_Size);
   Matrix_Init(&RLS->Mat.XT,1, X_Size, (float *)RLS->Data.XT);

	 RLS->Data.Lamda = (float *)malloc(RLS->sizeof_float);
   memset(RLS->Data.Lamda, 0, RLS->sizeof_float);
   Matrix_Init(&RLS->Mat.Lamda,1, 1, (float *)RLS->Data.Lamda);

	 RLS->Data.P = (float *)malloc(RLS->sizeof_float * P_Size * P_Size);
   memset(RLS->Data.P, 0, RLS->sizeof_float * P_Size * P_Size);
   Matrix_Init(&RLS->Mat.P, P_Size, P_Size, (float *)RLS->Data.P);

   RLS->Data.Y = (float *)malloc(RLS->sizeof_float * Y_Size);
   memset(RLS->Data.Y, 0, RLS->sizeof_float * Y_Size);
   Matrix_Init(&RLS->Mat.Y, Y_Size, 1, (float *)RLS->Data.Y);

   RLS->Data.U = (float *)malloc(RLS->sizeof_float * Y_Size);
   memset(RLS->Data.U, 0, RLS->sizeof_float * Y_Size);
   Matrix_Init(&RLS->Mat.U, Y_Size, 1, (float *)RLS->Data.U);

   RLS->Data.E = (float *)malloc(RLS->sizeof_float * Y_Size);
   memset(RLS->Data.E, 0, RLS->sizeof_float * Y_Size);
   Matrix_Init(&RLS->Mat.E, Y_Size, 1, (float *)RLS->Data.E);

	 RLS->Data.K_Numerator = (float *)malloc(RLS->sizeof_float * P_Size * P_Size);
   memset(RLS->Data.K_Numerator,0,RLS->sizeof_float * P_Size * P_Size);
   Matrix_Init(&RLS->Mat.K_Numerator, P_Size, P_Size, (float *)RLS->Data.K_Numerator);

	 RLS->Data.K_Denominator = (float *)malloc(RLS->sizeof_float );
   memset(RLS->Data.K_Denominator,0,RLS->sizeof_float);
   Matrix_Init(&RLS->Mat.K_Denominator, 1, 1, (float *)RLS->Data.K_Denominator);

	 RLS->Data.K = (float *)malloc(RLS->sizeof_float * X_Size);
   memset(RLS->Data.K,0,RLS->sizeof_float * X_Size);
   Matrix_Init(&RLS->Mat.K, X_Size, 1, (float *)RLS->Data.K);

	 RLS->Data.Cache_Matrix[0] = (float *)malloc(RLS->sizeof_float * X_Size * X_Size);
   memset(RLS->Data.Cache_Matrix[0],0,RLS->sizeof_float * X_Size * X_Size);
   Matrix_Init(&RLS->Mat.Cache_Matrix[0], X_Size, X_Size, (float *)RLS->Data.Cache_Matrix[0]);

	 RLS->Data.Cache_Matrix[1] = (float *)malloc(RLS->sizeof_float * X_Size * X_Size);
   memset(RLS->Data.Cache_Matrix[1],0,RLS->sizeof_float * X_Size * X_Size);
   Matrix_Init(&RLS->Mat.Cache_Matrix[1], X_Size, X_Size, (float *)RLS->Data.Cache_Matrix[1]);

	 RLS->Data.Output = (float *)malloc(RLS->sizeof_float * X_Size);
   memset(RLS->Data.Output, 0, RLS->sizeof_float * X_Size);
   Matrix_Init(&RLS->Mat.Output, RLS->X_Size, 1, (float *)RLS->Data.Output);
}

/**
 * @brief RLS 滤波器单步迭代更新
 *
 * 执行一次完整的递推最小二乘迭代，算法流程如下：
 *
 * 第一步：计算先验估计误差
 *   E(n) = Y(n) - U(n)
 *   其中 Y(n) 为期望响应，U(n) 为当前滤波器输出
 *
 * 第二步：计算增益向量 K(n)
 *   K(n) = P(n-1)*X(n) / (lambda + XT(n)*P(n-1)*X(n))
 *   分子 = P(n-1)*X(n)，分母 = lambda + XT(n)*P(n-1)*X(n)
 *
 * 第三步：更新逆自相关矩阵 P(n)
 *   P(n) = (1/lambda) * ( P(n-1) - K(n)*XT(n)*P(n-1) )
 *   遗忘因子 lambda 控制旧数据在估计中的权重：lambda 越小，旧数据遗忘越快
 *
 * 第四步：更新权系数向量 W(n)
 *   W(n) = W(n-1) + K(n)*E(n)
 *   用增益向量加权误差来修正权系数
 *
 * 数学原理：RLS 算法通过最小化加权误差平方和
 *   J(n) = SUM_{i=1}^{n} lambda^(n-i) * e^2(i)
 * 来递推估计最优滤波器系数。相比 LMS 算法，RLS 收敛速度更快，
 * 但计算复杂度为 O(N^2)，适用于对收敛速度要求较高的场景。
 *
 * @param RLS RLS 滤波器信息结构体指针
 */
void RLS_Update(Recursive_Least_Squares_Info_TypeDef *RLS)
{


  // 第一步：计算先验估计误差 E(n) = Y(n) - U(n)
	RLS->MatStatus = Matrix_Subtract(&RLS->Mat.Y,&RLS->Mat.U,&RLS->Mat.E);

  // 第二步：计算增益向量 K(n)
  // 步骤 2.1：计算分子 = P(n-1)*X(n)
	RLS->Mat.K_Numerator.numRows = RLS->Mat.P.numRows;
  RLS->Mat.K_Numerator.numCols = RLS->Mat.X.numCols;
	RLS->MatStatus = Matrix_Multiply(&RLS->Mat.P,& RLS->Mat.X,&RLS->Mat.K_Numerator);

	// 步骤 2.2：计算 XT(n) = X(n) 的转置
  RLS->MatStatus = Matrix_Transpose(&RLS->Mat.X,&RLS->Mat.XT);

	// 步骤 2.3：计算 XT(n)*P(n-1)
	RLS->Mat.Cache_Matrix[0].numRows = RLS->Mat.XT.numRows;
  RLS->Mat.Cache_Matrix[0].numCols = RLS->Mat.P.numCols;
	RLS->MatStatus = Matrix_Multiply(&RLS->Mat.XT,& RLS->Mat.P,&RLS->Mat.Cache_Matrix[0]);


	// 步骤 2.4：计算 XT(n)*P(n-1)*X(n)（标量值，作为分母的一部分）
  RLS->Mat.Cache_Matrix[1].numRows = 1;
  RLS->Mat.Cache_Matrix[1].numCols = 1;
	RLS->MatStatus = Matrix_Multiply(&RLS->Mat.Cache_Matrix[0],& RLS->Mat.X,&RLS->Mat.Cache_Matrix[1]);

	// 步骤 2.5：计算分母 = lambda + XT(n)*P(n-1)*X(n)
	RLS->Mat.Cache_Matrix[0].numRows = 1;
  RLS->Mat.Cache_Matrix[0].numCols = 1;
	RLS->MatStatus = Matrix_Add(&RLS->Mat.Lamda,&RLS->Mat.Cache_Matrix[1],&RLS->Mat.Cache_Matrix[0]);

  // 步骤 2.6：计算分母的倒数 = 1/(lambda + XT(n)*P(n-1)*X(n))
  RLS->MatStatus = Matrix_Inverse(&RLS->Mat.Cache_Matrix[0],&RLS->Mat.K_Denominator);


  // 步骤 2.7：K(n) = P(n-1)*X(n) / (lambda + XT(n)*P(n-1)*X(n))
  //          = 分子 * (1/分母)
	RLS->Mat.K.numRows = RLS->Mat.K_Numerator.numRows;
  RLS->Mat.K.numCols = RLS->Mat.K_Denominator.numCols;
	RLS->MatStatus = Matrix_Multiply(&RLS->Mat.K_Numerator,& RLS->Mat.K_Denominator,&RLS->Mat.K);


  // 第三步：更新逆自相关矩阵 P(n)
  // 步骤 3.1：计算 K(n) * XT(n)
  RLS->Mat.Cache_Matrix[0].numRows = RLS->Mat.K.numRows;
  RLS->Mat.Cache_Matrix[0].numCols = RLS->Mat.XT.numCols;
	RLS->MatStatus = Matrix_Multiply(&RLS->Mat.K,& RLS->Mat.XT,&RLS->Mat.Cache_Matrix[0]);

  // 步骤 3.2：计算 K(n) * XT(n) * P(n-1)
  RLS->Mat.Cache_Matrix[1].numRows = RLS->Mat.Cache_Matrix[0].numRows;
  RLS->Mat.Cache_Matrix[1].numCols = RLS->Mat.P.numCols;
	RLS->MatStatus = Matrix_Multiply(&RLS->Mat.Cache_Matrix[0],&RLS->Mat.P,&RLS->Mat.Cache_Matrix[1]);

  // 步骤 3.3：计算 P(n-1) - K(n)*XT(n)*P(n-1)
  RLS->Mat.Cache_Matrix[0].numRows = RLS->Mat.P.numRows;
  RLS->Mat.Cache_Matrix[0].numCols = RLS->Mat.P.numCols;
	RLS->MatStatus = Matrix_Subtract(&RLS->Mat.P,&RLS->Mat.Cache_Matrix[1],&RLS->Mat.Cache_Matrix[0]);

  // 步骤 3.4：准备标量因子 1/lambda
  RLS->Mat.Cache_Matrix[1].numRows = 1;
  RLS->Mat.Cache_Matrix[1].numCols = 1;
	RLS->Data.Cache_Matrix[1][0] = 1/RLS->Data.Lamda[0];

  // 步骤 3.5：P(n) = (1/lambda) * (P(n-1) - K(n)*XT(n)*P(n-1))
	RLS->MatStatus = Matrix_Multiply(&RLS->Mat.Cache_Matrix[1],&RLS->Mat.Cache_Matrix[0],&RLS->Mat.P);

  // 第四步：更新权系数 W(n) = W(n-1) + K(n)*E(n)
  // 步骤 4.1：计算 K(n)*E(n)
  RLS->Mat.Cache_Matrix[0].numRows = RLS->Mat.K.numRows;
  RLS->Mat.Cache_Matrix[0].numCols = RLS->Mat.E.numCols;
	RLS->MatStatus = Matrix_Multiply(&RLS->Mat.K,&RLS->Mat.E,&RLS->Mat.Cache_Matrix[0]);

  // 步骤 4.2：计算 W(n-1) + K(n)*E(n)，结果存入 Output
  RLS->MatStatus = Matrix_Add(&RLS->Mat.W,&RLS->Mat.Cache_Matrix[0],&RLS->Mat.Output);

  // 将更新后的权系数写回权系数数据缓冲区
  for (uint8_t i = 0; i < RLS->X_Size; i++)
  {
      RLS->Data.W[i] = RLS->Data.Output[i];
  }


}
