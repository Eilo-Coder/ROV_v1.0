/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : LPF.c
  * @brief          : 低通滤波器（一阶/二阶）
  ******************************************************************************
  * @attention      : 无
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "LPF.h"
#include "string.h"

/**
  * @brief  初始化一阶低通滤波器
  * @param  LPF: 滤波器结构体指针
  * @param  Alpha: 滤波系数（0 < Alpha < 1）
  * @retval 无
  * @note   Alpha 越小，滤波越平滑但滞后越大
  *         Alpha 越大，响应越快但滤波效果越弱
  */
void LowPassFilter1p_Init(LowPassFilter1p_Info_TypeDef *LPF, float Alpha)
{
    LPF->Initialized = false;
    LPF->Alpha  = Alpha;
    LPF->Input  = 0;
    LPF->Output = 0;
}

/**
  * @brief  更新一阶低通滤波器
  * @param  LPF: 滤波器结构体指针
  * @param  Input: 当前输入值
  * @retval 滤波后的输出值
  * @note   公式: Output = Alpha * Output + (1 - Alpha) * Input
  */
float LowPassFilter1p_Update(LowPassFilter1p_Info_TypeDef *LPF, float Input)
{
    LPF->Input = Input;

    if (LPF->Initialized == false)
    {
        LPF->Output      = LPF->Input;   /* 首次调用，直接用输入值初始化输出 */
        LPF->Initialized = true;
    }

    LPF->Output = LPF->Alpha * LPF->Output + (1.0f - LPF->Alpha) * LPF->Input;

    return LPF->Output;
}

/**
  * @brief  初始化二阶低通滤波器
  * @param  LPF: 滤波器结构体指针
  * @param  Alpha: 滤波系数数组（3 个系数）
  * @retval 无
  */
void LowPassFilter2p_Init(LowPassFilter2p_Info_TypeDef *LPF, float Alpha[3])
{
    memcpy(LPF->Alpha, Alpha, sizeof(LPF->Alpha));
    LPF->Input = 0;
    memset(LPF->Output, 0, sizeof(LPF->Output));
}

/**
  * @brief  更新二阶低通滤波器
  * @param  LPF: 滤波器结构体指针
  * @param  Input: 当前输入值
  * @retval 滤波后的输出值
  * @note   公式: Output[2] = Alpha[0]*Output[1] + Alpha[1]*Output[0] + Alpha[2]*Input
  *         Output[0] 和 Output[1] 分别为前两次的输出值
  */
float LowPassFilter2p_Update(LowPassFilter2p_Info_TypeDef *LPF, float Input)
{
    LPF->Input = Input;

    if (LPF->Initialized == false)
    {
        LPF->Output[0]   = LPF->Input;
        LPF->Output[1]   = LPF->Input;
        LPF->Output[2]   = LPF->Input;
        LPF->Initialized = true;
    }

    LPF->Output[0] = LPF->Output[1];
    LPF->Output[1] = LPF->Output[2];
    LPF->Output[2] = LPF->Alpha[0] * LPF->Output[1]
                   + LPF->Alpha[1] * LPF->Output[0]
                   + LPF->Alpha[2] * LPF->Input;

    return LPF->Output[2];
}
