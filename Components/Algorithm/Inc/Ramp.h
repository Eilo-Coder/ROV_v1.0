/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : Ramp.h
  * @brief          : 斜坡函数与滑动均值滤波器
  ******************************************************************************
  * @attention      : 无
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef RAMP_H
#define RAMP_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stdint.h"
#include "stdbool.h"
#include "string.h"

/* Defines ------------------------------------------------------------*/

#ifndef MA_MAX_LENGTH
#define MA_MAX_LENGTH 10    /* 滑动均值滤波器最大窗口长度，可在包含此头文件前自行定义 */
#endif

/* Exported types ------------------------------------------------------------*/

/**
  * @brief 滑动均值滤波器结构体
  */
typedef struct
{
    bool init;                     /*!< 初始化标志                              */
    float filter_buff[MA_MAX_LENGTH]; /*!< 滤波缓冲区（静态分配）              */
    uint16_t length;               /*!< 滤波窗口长度（<= MA_MAX_LENGTH）        */
    float input;                   /*!< 输入值                                  */
    float sum;                     /*!< 累加和                                  */
    float output;                  /*!< 滤波输出值                              */
} MovingAverage_Info_TypeDef;

/* Exported functions prototypes ---------------------------------------------*/

/** @brief 浮点型斜坡函数，以限幅步长逼近目标值 */
extern float f_Ramp_Calc(float input, float target, float ramp);

/** @brief 初始化滑动均值滤波器 */
extern void MovingAverage_Init(MovingAverage_Info_TypeDef *MA, uint16_t length);

/** @brief 更新滑动均值滤波器，返回滤波后的值 */
extern float MovingAverage_Update(MovingAverage_Info_TypeDef *MA, float input);

#endif /* RAMP_H */
