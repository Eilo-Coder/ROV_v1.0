/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : LPF.h
  * @brief          : 低通滤波器接口
  ******************************************************************************
  * @attention      : 无
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef ALGORITHM_LPF_H
#define ALGORITHM_LPF_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "Config.h"

/* Exported types ------------------------------------------------------------*/

/**
  * @brief 一阶低通滤波器结构体
  */
typedef struct
{
    bool Initialized;       /* 初始化标志                                     */
    float Input;            /* 当前输入                                       */
    float Output;           /* 滤波输出值                                     */
    float Alpha;            /* 滤波系数（0 < Alpha < 1）                       */
} LowPassFilter1p_Info_TypeDef;

/**
  * @brief 二阶低通滤波器结构体
  */
typedef struct
{
    bool Initialized;       /* 初始化标志                                     */
    float Input;            /* 当前输入                                       */
    float Output[3];        /* 输出：当前 + 前两次                            */
    float Alpha[3];         /* 三个滤波系数                                   */
} LowPassFilter2p_Info_TypeDef;

/* Extern Functions Prototypes ---------------------------------------------*/

extern void LowPassFilter1p_Init(LowPassFilter1p_Info_TypeDef *LPF, float Alpha);
extern float LowPassFilter1p_Update(LowPassFilter1p_Info_TypeDef *lpf, float input);
extern void LowPassFilter2p_Init(LowPassFilter2p_Info_TypeDef *lpf, float alpha[3]);
extern float LowPassFilter2p_Update(LowPassFilter2p_Info_TypeDef *lpf, float input);

#ifdef __cplusplus
}
#endif

#endif /* ALGORITHM_LPF_H */
