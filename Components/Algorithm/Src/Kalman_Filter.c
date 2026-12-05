/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : Kalman_Filter.c
  * @brief          : 通用线性卡尔曼滤波器实现，基于 CMSIS-DSP 矩阵运算
  ******************************************************************************
  * @attention      : 所有矩阵内存通过 User_malloc 动态分配，使用完毕后需手动释放
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "Kalman_Filter.h"
#include "string.h"

/* Private function prototypes -----------------------------------------------*/

static void Kalman_Filter_Measurement_Update(KalmanFilter_Info_TypeDef *KF);
static void Kalman_Filter_Xhatminus_Update(KalmanFilter_Info_TypeDef *KF);
static void Kalman_Filter_Pminus_Update(KalmanFilter_Info_TypeDef *KF);
static void Kalman_Filter_K_Update(KalmanFilter_Info_TypeDef *KF);
static void Kalman_Filter_Xhat_Update(KalmanFilter_Info_TypeDef *KF);
static void Kalman_Filter_P_Update(KalmanFilter_Info_TypeDef *KF);

/* Public functions ----------------------------------------------------------*/

void Kalman_Filter_Init(KalmanFilter_Info_TypeDef *KF,uint8_t Xhat_Size,uint8_t U_Size,uint8_t Z_Size)
{
    /* 更新 float/double 类型字节大小 */
    KF->sizeof_float = sizeof(float);
    KF->sizeof_double = sizeof(double);

    /* 判断向量长度是否有效 */
    if(Xhat_Size == 0 || Z_Size == 0)
    {
        KF->MatStatus = ARM_MATH_LENGTH_ERROR;
    }

    /* 初始化状态向量维度 */
    KF->Xhat_Size = Xhat_Size;

    /* 初始化控制向量维度 */
    KF->U_Size = U_Size;

    /* 初始化测量向量维度 */
    KF->Z_Size = Z_Size;

    /* 初始化卡方检验矩阵 */
    memset(KF->ChiSquareTest.ChiSquare_Data,0,sizeof(KF->ChiSquareTest.ChiSquare_Data));
    Matrix_Init(&KF->ChiSquareTest.ChiSquare_Matrix, 1, 1, (float *)KF->ChiSquareTest.ChiSquare_Data);

    /* 初始化外部测量向量 */
    KF->MeasuredVector = (float *)User_malloc(KF->sizeof_float * Z_Size);
    memset(KF->MeasuredVector, 0, KF->sizeof_float * Z_Size);

    /* 初始化后验估计向量 Xhat */
    KF->Data.Xhat = (float *)User_malloc(KF->sizeof_float * Xhat_Size);
    memset(KF->Data.Xhat, 0, KF->sizeof_float * Xhat_Size);
    Matrix_Init(&KF->Mat.Xhat, KF->Xhat_Size, 1, (float *)KF->Data.Xhat);

    /* 初始化先验估计向量 Xhatminus */
    KF->Data.Xhatminus = (float *)User_malloc(KF->sizeof_float * Xhat_Size);
    memset(KF->Data.Xhatminus, 0, KF->sizeof_float * Xhat_Size);
    Matrix_Init(&KF->Mat.Xhatminus, KF->Xhat_Size, 1, (float *)KF->Data.Xhatminus);

    /* 初始化测量向量 Z */
    KF->Data.Z = (float *)User_malloc(KF->sizeof_float * Z_Size);
    memset(KF->Data.Z, 0, KF->sizeof_float * Z_Size);
    Matrix_Init(&KF->Mat.Z, KF->Z_Size, 1, (float *)KF->Data.Z);

    if (KF->U_Size != 0)
    {
        /* 初始化外部控制向量 */
        KF->ControlVector = (float *)User_malloc(KF->sizeof_float * U_Size);
        memset(KF->ControlVector, 0, KF->sizeof_float * U_Size);

        /* 初始化控制向量 U */
        KF->Data.U = (float *)User_malloc(KF->sizeof_float * U_Size);
        memset(KF->Data.U, 0, KF->sizeof_float * U_Size);
        Matrix_Init(&KF->Mat.U, KF->U_Size, 1, (float *)KF->Data.U);

        /* 初始化控制矩阵 B */
        KF->Data.B = (float *)User_malloc(KF->sizeof_float * Xhat_Size * U_Size);
        memset(KF->Data.B, 0, KF->sizeof_float * Xhat_Size * U_Size);
        Matrix_Init(&KF->Mat.B, KF->Xhat_Size, KF->U_Size, (float *)KF->Data.B);
    }

    /* 初始化状态转移矩阵 A */
    KF->Data.A = (float *)User_malloc(KF->sizeof_float * Xhat_Size * Xhat_Size);
    memset(KF->Data.A, 0, KF->sizeof_float * Xhat_Size * Xhat_Size);
    Matrix_Init(&KF->Mat.A, KF->Xhat_Size, KF->Xhat_Size, (float *)KF->Data.A);

    KF->Data.AT = (float *)User_malloc(KF->sizeof_float * Xhat_Size * Xhat_Size);
    memset(KF->Data.AT, 0, KF->sizeof_float * Xhat_Size * Xhat_Size);
    Matrix_Init(&KF->Mat.AT, KF->Xhat_Size, KF->Xhat_Size, (float *)KF->Data.AT);

    /* 初始化测量矩阵 H */
    KF->Data.H = (float *)User_malloc(KF->sizeof_float * Z_Size * Xhat_Size);
    memset(KF->Data.H, 0, KF->sizeof_float * Z_Size * Xhat_Size);
    Matrix_Init(&KF->Mat.H, KF->Z_Size, KF->Xhat_Size, (float *)KF->Data.H);

    KF->Data.HT = (float *)User_malloc(KF->sizeof_float * Xhat_Size * Z_Size);
    memset(KF->Data.HT, 0, KF->sizeof_float * Xhat_Size * Z_Size);
    Matrix_Init(&KF->Mat.HT, KF->Xhat_Size, KF->Z_Size, (float *)KF->Data.HT);

    /* 初始化后验协方差矩阵 P */
    KF->Data.P = (float *)User_malloc(KF->sizeof_float * Xhat_Size * Xhat_Size);
    memset(KF->Data.P, 0, KF->sizeof_float * Xhat_Size * Xhat_Size);
    Matrix_Init(&KF->Mat.P, KF->Xhat_Size, KF->Xhat_Size, (float *)KF->Data.P);

    /* 初始化先验协方差矩阵 Pminus */
    KF->Data.Pminus = (float *)User_malloc(KF->sizeof_float * Xhat_Size * Xhat_Size);
    memset(KF->Data.Pminus, 0, KF->sizeof_float * Xhat_Size * Xhat_Size);
    Matrix_Init(&KF->Mat.Pminus, KF->Xhat_Size, KF->Xhat_Size, (float *)KF->Data.Pminus);

    /* 初始化过程噪声协方差矩阵 Q */
    KF->Data.Q = (float *)User_malloc(KF->sizeof_float * Xhat_Size * Xhat_Size);
    memset(KF->Data.Q, 0, KF->sizeof_float * Xhat_Size * Xhat_Size);
    Matrix_Init(&KF->Mat.Q, KF->Xhat_Size, KF->Xhat_Size, (float *)KF->Data.Q);

    /* 初始化测量噪声协方差矩阵 R */
    KF->Data.R = (float *)User_malloc(KF->sizeof_float * Z_Size * Z_Size);
    memset(KF->Data.R, 0, KF->sizeof_float * Z_Size * Z_Size);
    Matrix_Init(&KF->Mat.R, KF->Z_Size, KF->Z_Size, (float *)KF->Data.R);

    /* 初始化卡尔曼增益矩阵 K */
    KF->Data.K = (float *)User_malloc(KF->sizeof_float * Xhat_Size * Z_Size);
    memset(KF->Data.K, 0, KF->sizeof_float * Xhat_Size * Z_Size);
    Matrix_Init(&KF->Mat.K, KF->Xhat_Size, KF->Z_Size, (float *)KF->Data.K);

    /* 初始化 K 分母矩阵 (K_denominator = H Pminus HT + R) */
    KF->Data.K_denominator = (float *)User_malloc(KF->sizeof_float * KF->Xhat_Size * KF->Xhat_Size);
    memset(KF->Data.K_denominator, 0, KF->sizeof_float * KF->Xhat_Size * KF->Xhat_Size);
    Matrix_Init(&KF->Mat.K_denominator, KF->Xhat_Size, KF->Xhat_Size, (float *)KF->Data.K_denominator);

    /* 初始化计算缓存矩阵 */
    KF->Data.Cache_Matrix[0] = (float *)User_malloc(KF->sizeof_float * KF->Xhat_Size * KF->Xhat_Size);
    memset(KF->Data.Cache_Matrix[0],0,KF->sizeof_float * KF->Xhat_Size * KF->Xhat_Size);
    Matrix_Init(&KF->Mat.Cache_Matrix[0], KF->Xhat_Size, KF->Xhat_Size, (float *)KF->Data.Cache_Matrix[0]);

    KF->Data.Cache_Matrix[1] = (float *)User_malloc(KF->sizeof_float * KF->Xhat_Size * KF->Xhat_Size);
    memset(KF->Data.Cache_Matrix[1],0,KF->sizeof_float * KF->Xhat_Size * KF->Xhat_Size);
    Matrix_Init(&KF->Mat.Cache_Matrix[1], KF->Xhat_Size, KF->Xhat_Size, (float *)KF->Data.Cache_Matrix[1]);

    /* 初始化计算缓存向量 */
    KF->Data.Cache_Vector[0] = (float *)User_malloc(KF->sizeof_float * KF->Xhat_Size);
    memset(KF->Data.Cache_Vector[0],0,KF->sizeof_float * KF->Xhat_Size);
    Matrix_Init(&KF->Mat.Cache_Vector[0], KF->Xhat_Size, 1, (float *)KF->Data.Cache_Vector[0]);

    KF->Data.Cache_Vector[1] = (float *)User_malloc(KF->sizeof_float * KF->Xhat_Size);
    memset(KF->Data.Cache_Vector[1],0,KF->sizeof_float * KF->Xhat_Size);
    Matrix_Init(&KF->Mat.Cache_Vector[1], KF->Xhat_Size, 1, (float *)KF->Data.Cache_Vector[1]);

    /* 初始化滤波器输出 */
    KF->Output = (float *)User_malloc(KF->sizeof_float * Xhat_Size);
    memset(KF->Output, 0, KF->sizeof_float * Xhat_Size);
}

/**
  * @brief  卡尔曼滤波单步更新
  * @param  KF: 卡尔曼滤波器信息结构体指针
  * @retval 滤波后状态估计向量指针
  * @note   依次执行测量更新、先验估计、先验协方差、增益、后验估计、
  *         后验协方差更新，并在每步之间调用用户自定义函数（可跳过某步）
  */
float *Kalman_Filter_Update(KalmanFilter_Info_TypeDef *KF)
{
    /* 更新测量信息 */
    Kalman_Filter_Measurement_Update(KF);
    /* 用户自定义函数 0 */
    if(KF->User_Function0 != NULL)
    {
      KF->User_Function0(KF);
    }

    /* 更新先验估计 */
    Kalman_Filter_Xhatminus_Update(KF);
    /* 用户自定义函数 1 */
    if(KF->User_Function1 != NULL)
    {
      KF->User_Function1(KF);
    }

    /* 更新先验协方差矩阵 */
    Kalman_Filter_Pminus_Update(KF);
    /* 用户自定义函数 2 */
    if(KF->User_Function2 != NULL)
    {
      KF->User_Function2(KF);
    }
    /* 更新卡尔曼增益 */
    Kalman_Filter_K_Update(KF);
    /* 用户自定义函数 3 */
    if(KF->User_Function3 != NULL)
    {
      KF->User_Function3(KF);
    }

    /* 更新后验估计 */
    Kalman_Filter_Xhat_Update(KF);
    /* 用户自定义函数 4 */
    if(KF->User_Function4 != NULL)
    {
      KF->User_Function4(KF);
    }

    /* 更新后验协方差矩阵 */
    Kalman_Filter_P_Update(KF);
    /* 用户自定义函数 5 */
    if(KF->User_Function5 != NULL)
    {
      KF->User_Function5(KF);
    }

    /* 用户自定义函数 6 */
    if(KF->User_Function6 != NULL)
    {
      KF->User_Function6(KF);
    }

    /* 更新卡尔曼滤波器输出 */
    memcpy(KF->Output, KF->Data.Xhat, KF->sizeof_float * KF->Xhat_Size);

    return KF->Output;
}

/* Private functions ---------------------------------------------------------*/

static void Kalman_Filter_Measurement_Update(KalmanFilter_Info_TypeDef *KF)
{
    /* 从外部测量向量更新测量向量 */
    memcpy(KF->Data.Z, KF->MeasuredVector, KF->sizeof_float * KF->Z_Size);

    /* 清零外部测量向量 */
    memset(KF->MeasuredVector, 0, KF->sizeof_float * KF->Z_Size);

    if(KF->U_Size > 0)
    {
      /* 从外部控制向量更新控制向量 */
      memcpy(KF->Data.U, KF->ControlVector, KF->sizeof_float * KF->U_Size);
    }
}

static void Kalman_Filter_Xhatminus_Update(KalmanFilter_Info_TypeDef *KF)
{
    /* 跳过此步骤，由用户自定义函数替代 */
    if(KF->SkipStep1 == 1)
    {
      return;
    }

    if(KF->U_Size > 0)
    {
        /* Cache_Vector[0] = A Xhat(k-1) */
        KF->Mat.Cache_Vector[0].numRows = KF->Xhat_Size;
        KF->Mat.Cache_Vector[0].numCols = 1;
        KF->MatStatus = Matrix_Multiply(&KF->Mat.A, &KF->Mat.Xhat, &KF->Mat.Cache_Vector[0]);

        /* Cache_Vector[1] = B u(k-1) */
        KF->Mat.Cache_Vector[0].numRows = KF->Xhat_Size;
        KF->Mat.Cache_Vector[0].numCols = 1;
        KF->MatStatus = Matrix_Multiply(&KF->Mat.B, &KF->Mat.U, &KF->Mat.Cache_Vector[1]);

        /* Xhatminus = A Xhat(k-1) + B u(k-1) */
        KF->MatStatus = Matrix_Add(&KF->Mat.Cache_Vector[0], &KF->Mat.Cache_Vector[1], &KF->Mat.Xhatminus);
    }
    /* 无控制向量的情况 */
    else
    {
        /* Xhatminus = A Xhat(k-1) */
        KF->MatStatus = Matrix_Multiply(&KF->Mat.A, &KF->Mat.Xhat, &KF->Mat.Xhatminus);
    }
}


static void Kalman_Filter_Pminus_Update(KalmanFilter_Info_TypeDef *KF)
{
    /* 跳过此步骤，由用户自定义函数替代 */
    if(KF->SkipStep2 == 1)
    {
      return;
    }

    /* 计算 AT = A 的转置 */
    KF->MatStatus = Matrix_Transpose(&KF->Mat.A, &KF->Mat.AT);

    /* Pminus = A P(k-1) */
    KF->MatStatus = Matrix_Multiply(&KF->Mat.A, &KF->Mat.P, &KF->Mat.Pminus);

    /* Cache_Matrix[0] = A P(k-1) AT */
    KF->Mat.Cache_Matrix[0].numRows = KF->Mat.Pminus.numRows;
    KF->Mat.Cache_Matrix[0].numCols = KF->Mat.AT.numCols;
    KF->MatStatus = Matrix_Multiply(&KF->Mat.Pminus, &KF->Mat.AT, &KF->Mat.Cache_Matrix[0]);

    /* Pminus = A P(k-1) AT + Q */
    KF->MatStatus = Matrix_Add(&KF->Mat.Cache_Matrix[0], &KF->Mat.Q, &KF->Mat.Pminus);
}


static void Kalman_Filter_K_Update(KalmanFilter_Info_TypeDef *KF)
{
    /* 跳过此步骤，由用户自定义函数替代 */
    if(KF->SkipStep3 == 1)
    {
      return;
    }

    /* 计算 HT = H 的转置 */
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

    /* Cache_Matrix[0] = Pminus·HT */
    KF->Mat.Cache_Matrix[0].numRows = KF->Mat.Pminus.numRows;
    KF->Mat.Cache_Matrix[0].numCols = KF->Mat.HT.numCols;
    KF->MatStatus = Matrix_Multiply(&KF->Mat.Pminus, &KF->Mat.HT, &KF->Mat.Cache_Matrix[0]);

    /* K = Pminus·HT / (H·Pminus·HT + R) */
    KF->MatStatus = Matrix_Multiply(&KF->Mat.Cache_Matrix[0], &KF->Mat.Cache_Matrix[1], &KF->Mat.K);
}


static void Kalman_Filter_Xhat_Update(KalmanFilter_Info_TypeDef *KF)
{
    /* 跳过此步骤，由用户自定义函数替代 */
    if(KF->SkipStep4 == 1)
    {
      return;
    }

    /* Cache_Vector[0] = H Xhatminus */
    KF->Mat.Cache_Vector[0].numRows = KF->Mat.H.numRows;
    KF->Mat.Cache_Vector[0].numCols = 1;
    KF->MatStatus = Matrix_Multiply(&KF->Mat.H, &KF->Mat.Xhatminus, &KF->Mat.Cache_Vector[0]);

    /* Cache_Vector[1] = z(k) - H·Xhatminus */
    KF->Mat.Cache_Vector[1].numRows = KF->Mat.Z.numRows;
    KF->Mat.Cache_Vector[1].numCols = 1;
    KF->MatStatus = Matrix_Subtract(&KF->Mat.Z, &KF->Mat.Cache_Vector[0], &KF->Mat.Cache_Vector[1]);

    /* Cache_Vector[0] = K(k)·(z(k) - H·Xhatminus) */
    KF->Mat.Cache_Vector[0].numRows = KF->Mat.K.numRows;
    KF->Mat.Cache_Vector[0].numCols = 1;
    KF->MatStatus = Matrix_Multiply(&KF->Mat.K, &KF->Mat.Cache_Vector[1], &KF->Mat.Cache_Vector[0]);

    /* Xhat = Xhatminus + K(k)·(z(k) - H·Xhatminus) */
    KF->MatStatus = Matrix_Add(&KF->Mat.Xhatminus, &KF->Mat.Cache_Vector[0], &KF->Mat.Xhat);
}


static void Kalman_Filter_P_Update(KalmanFilter_Info_TypeDef *KF)
{
    /* 跳过此步骤，由用户自定义函数替代 */
    if(KF->SkipStep5 == 1)
    {
      return;
    }

    /* Cache_Matrix[0] = K(k)·H */
    KF->Mat.Cache_Matrix[0].numRows = KF->Mat.K.numRows;
    KF->Mat.Cache_Matrix[0].numCols = KF->Mat.H.numCols;
    KF->MatStatus = Matrix_Multiply(&KF->Mat.K, &KF->Mat.H, &KF->Mat.Cache_Matrix[0]);

    /* Cache_Matrix[1] = K(k)·H·Pminus */
    KF->Mat.Cache_Matrix[1].numRows = KF->Mat.Cache_Matrix[0].numRows;
    KF->Mat.Cache_Matrix[1].numCols = KF->Mat.Pminus.numCols;
    KF->MatStatus = Matrix_Multiply(&KF->Mat.Cache_Matrix[0], &KF->Mat.Pminus, &KF->Mat.Cache_Matrix[1]);

    /* P = (I - K(k)·H)·Pminus */
    KF->MatStatus = Matrix_Subtract(&KF->Mat.Pminus, &KF->Mat.Cache_Matrix[1], &KF->Mat.P);
}


