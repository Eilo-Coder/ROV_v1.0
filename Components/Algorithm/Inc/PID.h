/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : PID.h
  * @brief          : PID 控制器模块（位置式 + 增量式）
  ******************************************************************************
  * @attention      : 依赖 LPF 模块进行微分滤波
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef ALGORITHM_PID_H
#define ALGORITHM_PID_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "Config.h"
#include "LPF.h"

/* Defines ------------------------------------------------------------------*/

/** @brief 变量限幅宏（如果 x 超出 [min, max] 则钳位） */
#define VAL_LIMIT(x, min, max) do {        \
    if ((x) > (max)) { (x) = (max); }      \
    else if ((x) < (min)) { (x) = (min); } \
} while (0U)

#ifndef PID_PARAMETER_NUM
#define PID_PARAMETER_NUM 7               /* PID 参数数组长度 */
#endif

/* Exported types ------------------------------------------------------------*/

/** @brief PID 错误 / 状态码 */
typedef enum
{
    PID_ERROR_NONE   = 0x00U,  /* 无错误                       */
    PID_FAILED_INIT  = 0x01U,  /* 初始化失败                    */
    PID_CALC_NANINF  = 0x02U,  /* 计算产生了 NaN 或 Infinity    */
    PID_Status_NUM,
} PID_Status_e;

/** @brief PID 控制器类型 */
typedef enum
{
    PID_Type_None = 0x00U,     /* 未指定                        */
    PID_POSITION  = 0x01U,     /* 位置式 PID                    */
    PID_VELOCITY  = 0x02U,     /* 增量式 PID                    */
    PID_TYPE_NUM,
} PID_Type_e;

/** @brief PID 错误处理结构体 */
typedef struct
{
    uint16_t ErrorCount;       /* 错误判断计数器                */
    PID_Status_e Status;       /* 当前错误状态                  */
} PID_ErrorHandler_Typedef;

/** @brief PID 参数结构体 */
typedef struct
{
    float KP;                  /* 比例系数                      */
    float KI;                  /* 积分系数                      */
    float KD;                  /* 微分系数                      */
    float Alpha;               /* 微分一阶低通滤波器系数        */
    float Deadband;            /* 死区（误差绝对值 < Deadband 时停止计算） */
    float LimitIntegral;       /* 积分限幅                      */
    float LimitOutput;         /* 总输出限幅                    */
} PID_Parameter_Typedef;

/** @brief PID 控制器信息结构体 */
typedef struct _PID_TypeDef
{
    PID_Type_e Type;           /* PID 类型：位置式 / 增量式     */

    float Target;              /* 目标值                        */
    float Measure;             /* 实际测量值                    */

    float Err[3];              /* 误差 [0]当前 [1]上次 [2]上上次 */
    float Integral;            /* 误差积分累加                  */
    float Pout;                /* 比例输出 = KP * Err[0]       */
    float Iout;                /* 积分输出 = KI * Integral     */
    float Dout;                /* 位置式对测量做微分，避免目标阶跃冲击 */
    bool HasHistory;          /* 清零后首拍仅使用 P/I */
    float Output;              /* 总输出 = Pout + Iout + Dout  */

    LowPassFilter1p_Info_TypeDef Dout_LPF;           /* 微分输出一阶滤波 */

    PID_Parameter_Typedef Param;                     /* PID 参数          */
    PID_ErrorHandler_Typedef ERRORHandler;           /* 错误处理          */

    /** @brief 加载 PID 参数的函数指针 */
    PID_Status_e (*PID_Param_Init)(struct _PID_TypeDef *PID, float *Param);

    /** @brief 清除 PID 计算值的函数指针 */
    void (*PID_Calc_Clear)(struct _PID_TypeDef *PID);

} PID_Info_TypeDef;

/* Exported functions prototypes ---------------------------------------------*/

void PID_Init(PID_Info_TypeDef *PID, PID_Type_e Type, float Param[PID_PARAMETER_NUM]);
/* periods 是距离上次采样经过的标定周期数，航向环打开 wrap_deg。 */
float PID_CalculateSample(PID_Info_TypeDef *PID, float Target, float Measure,
                          float periods, bool wrap_deg);
float PID_Calculate(PID_Info_TypeDef *PID, float Target, float Measure);

#ifdef __cplusplus
}
#endif

#endif /* ALGORITHM_PID_H */
