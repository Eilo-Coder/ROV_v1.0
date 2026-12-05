/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : Ramp.c
  * @brief          : 斜坡函数与滑动均值滤波器
  ******************************************************************************
  * @attention      : 滤波器缓冲区使用静态数组，最大窗口长度 MA_MAX_LENGTH = 32
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "Ramp.h"

/**
  * @brief  浮点型斜坡函数（带斜率限制）
  * @param  input: 当前输入值
  * @param  target: 目标值
  * @param  ramp: 最大步长（每拍允许的最大变化量）
  * @retval 斜坡输出值
  * @note   将 input 以 ramp 为限幅逐步逼近 target，
  *         避免信号突变，常用于 PID 目标值的平滑过渡
  */
float f_Ramp_Calc(float input, float target, float ramp)
{
    float error = target - input;
    float output = input;

    if (error > 0)
    {
        if (error > ramp)  output += ramp;
        else               output += error;
    }
    else
    {
        if (error < -ramp) output -= ramp;
        else               output += error;
    }

    return output;
}

/**
  * @brief  初始化滑动均值滤波器
  * @param  MA: 滤波器结构体指针
  * @param  length: 滤波窗口长度（<= MA_MAX_LENGTH）
  * @retval 无
  * @note   使用静态缓冲区，无堆内存分配，无碎片化问题
  */
void MovingAverage_Init(MovingAverage_Info_TypeDef *MA, uint16_t length)
{
    if (length > MA_MAX_LENGTH)
        return;

    MA->length = length;

    memset(MA->filter_buff, 0, sizeof(MA->filter_buff));

    MA->input  = 0;
    MA->output = 0;
    MA->sum    = 0;
    MA->init   = true;
}

/**
  * @brief  更新滑动均值滤波器
  * @param  MA: 滤波器结构体指针
  * @param  input: 当前输入采样值
  * @retval 滤波后的输出值
  * @note   将所有样本右移一位，新样本放入 buffer[0]，计算算术平均
  */
float MovingAverage_Update(MovingAverage_Info_TypeDef *MA, float input)
{
    if (MA->init != true)
    {
        return 0;
    }

    /* 缓冲区右移，为最新样本腾出位置（必须倒序，否则会把 buffer[0] 复制到所有位置） */
    for (uint16_t i = MA->length - 1; i > 0; i--)
    {
        MA->filter_buff[i] = MA->filter_buff[i - 1];
    }

    /* 新样本放入缓冲区头部 */
    MA->filter_buff[0] = input;
    MA->input = input;

    /* 累加求和 */
    MA->sum = 0;
    for (uint16_t i = 0; i < MA->length; i++)
    {
        MA->sum += MA->filter_buff[i];
    }

    /* 计算均值 */
    MA->output = MA->sum / (float)MA->length;

    return MA->output;
}
