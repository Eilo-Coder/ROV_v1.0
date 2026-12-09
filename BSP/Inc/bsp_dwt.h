/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : bsp_dwt.h
  * @brief          : DWT 周期计数器（微秒级时间戳 / 阻塞延时）接口
  ******************************************************************************
  * @attention      : 无
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef BSP_DWT_H
#define BSP_DWT_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stdint.h"

/* Exported types ------------------------------------------------------------*/

/**
  * @brief  DWT 时间结构体（秒 + 毫秒 + 微秒）
  */
typedef struct
{
    uint32_t s;  /**< 秒 */
    uint16_t ms;  /**< 毫秒 */
    uint16_t us;  /**< 微秒 */
} DWT_Time_Typedef;

/* Exported macros -----------------------------------------------------------*/

/**
  * @brief  测量代码块执行耗时
  * @param  dt: 存储耗时的 float 变量（单位秒）
  * @param  code: 待测量的代码块
  * @usage
  *   static float my_func_dt;
  *   TIME_ELAPSE(my_func_dt, {
  *       Function1(a);
  *       Function2(b);
  *   });
  *   // my_func_dt 为执行耗时，单位秒
  */
#define TIME_ELAPSE(dt, code)                \
    do                                       \
    {                                        \
        float tstart = DWT_GetTimeline_s();  \
        code;                                \
        dt = DWT_GetTimeline_s() - tstart;   \
    } while (0)

/* Exported functions --------------------------------------------------------*/

void BSP_DWT_Init(uint32_t CPU_Freq_mHz);           /* 初始化 DWT                   */
void DWT_SysTimeUpdate(void);                        /* 更新时间线                   */
float DWT_GetTimeline_s(void);                       /* 获取当前时间（秒）           */
float DWT_GetTimeline_ms(void);                      /* 获取当前时间（毫秒）         */
uint64_t DWT_GetTimeline_us(void);                   /* 获取当前时间（微秒）         */
float DWT_GetDeltaT(uint32_t *cnt_last);             /* 获取两次调用间隔（秒）       */
double DWT_GetDeltaT64(uint32_t *cnt_last);          /* 获取两次调用间隔（秒,双精度）*/
void DWT_Delay(float Delay);                         /* 阻塞延时（秒）               */
void DWT_Delay_us(uint32_t us);                      /* 阻塞延时（微秒）             */
void DWT_Delay_ms(uint32_t ms);                      /* 阻塞延时（毫秒）             */

#ifdef __cplusplus
}
#endif

#endif /* BSP_DWT_H */
