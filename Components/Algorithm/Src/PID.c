/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : PID.c
  * @brief          : PID 控制器实现（位置式 + 增量式，微分滤波）
  ******************************************************************************
  * @attention      : 依赖 LPF 模块（D 项一阶低通滤波）
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "PID.h"
#include "math.h"
#include "string.h"

/* Private function prototypes -----------------------------------------------*/

static PID_Status_e PID_Param_Init(PID_Info_TypeDef *PID, float Param[PID_PARAMETER_NUM]);
static void PID_Calc_Clear(PID_Info_TypeDef *PID);
static void PID_ErrorHandle(PID_Info_TypeDef *PID);

/* Public functions ----------------------------------------------------------*/

/**
  * @brief  初始化 PID 控制器
  * @param  PID: PID 控制器结构体
  * @param  Type: PID 类型（PID_POSITION / PID_VELOCITY）
  * @param  Param: 参数数组
  */
void PID_Init(PID_Info_TypeDef *PID, PID_Type_e Type, float Param[PID_PARAMETER_NUM])
{
    PID->Type = Type;

    PID->PID_Calc_Clear = PID_Calc_Clear;
    PID->PID_Param_Init = PID_Param_Init;

    PID->PID_Calc_Clear(PID);
    PID->ERRORHandler.Status = PID->PID_Param_Init(PID, Param);
}

/**
  * @brief  PID 计算
  * @param  PID: PID 控制器结构体
  * @param  Target: 目标值
  * @param  Measure: 实际测量值
  * @retval PID 控制器输出值
  */
float PID_Calculate(PID_Info_TypeDef *PID, float Target, float Measure)
{
    return PID_CalculateSample(PID, Target, Measure, 1.0f, false);
}

static float PID_WrapDelta(float deg)
{
    if (deg > 180.0f) deg -= 360.0f;
    if (deg <= -180.0f) deg += 360.0f;
    return deg;
}

float PID_CalculateSample(PID_Info_TypeDef *PID, float Target, float Measure,
                          float periods, bool wrap_deg)
{
    if (!isfinite(Target) || !isfinite(Measure) || !isfinite(periods) || periods <= 0.0f)
    {
        PID->PID_Calc_Clear(PID);
        PID->ERRORHandler.Status = PID_CALC_NANINF;
        return 0.0f;
    }
    float delta = PID->HasHistory ? PID->Measure - Measure : 0.0f;
    if (wrap_deg) delta = PID_WrapDelta(delta);
    /* 检查错误状态 */
    PID_ErrorHandle(PID);
    if (PID->ERRORHandler.Status != PID_ERROR_NONE)
    {
        PID->PID_Calc_Clear(PID);
        return 0;
    }

    PID->Target  = Target;
    PID->Measure = Measure;

    /* 滑动误差窗口 */
    PID->Err[2] = PID->Err[1];
    PID->Err[1] = PID->Err[0];
    PID->Err[0] = PID->Target - PID->Measure;
    if (wrap_deg) PID->Err[0] = PID_WrapDelta(PID->Err[0]);

    if (!PID->HasHistory)
    {
        PID->Err[1] = PID->Err[2] = PID->Err[0];
        PID->HasHistory = true;
    }
    if (PID->Type == PID_POSITION && fabsf(PID->Err[0]) < PID->Param.Deadband)
    {
        PID->PID_Calc_Clear(PID);
        return 0.0f;
    }

    /* 死区判断：误差绝对值小于 Deadband 时跳过计算 */
    if (fabsf(PID->Err[0]) >= PID->Param.Deadband)
    {
        if (PID->Type == PID_POSITION)
        {
            /* 增益以 5 ms 为基准，按实际采样间隔归一化。 */
            float integral = PID->Param.KI == 0.0f ? 0.0f :
                             PID->Integral + PID->Err[0] * periods;
            VAL_LIMIT(integral, -PID->Param.LimitIntegral, PID->Param.LimitIntegral);
            PID->Pout = PID->Param.KP * PID->Err[0];
            PID->Dout = PID->Param.KD * delta / periods;

            /* D 项一阶低通滤波（抑制高频噪声） */
            if (PID->Param.Alpha > 0.0f && PID->Param.Alpha < 1.0f)
                PID->Dout = LowPassFilter1p_Update(&PID->Dout_LPF, PID->Dout);

            /* 输出打满时禁止继续同向积分，反向可立即退出饱和。 */
            float candidate = PID->Pout + PID->Dout + PID->Param.KI * integral;
            float change = PID->Param.KI * (integral - PID->Integral);
            if (!((candidate > PID->Param.LimitOutput && change > 0.0f) ||
                  (candidate < -PID->Param.LimitOutput && change < 0.0f)))
                PID->Integral = integral;
            PID->Iout = PID->Param.KI * PID->Integral;
            PID->Output = PID->Pout + PID->Iout + PID->Dout;
            VAL_LIMIT(PID->Output, -PID->Param.LimitOutput, PID->Param.LimitOutput);
        }
        else if (PID->Type == PID_VELOCITY)
        {
            /* 增量式 PID */
            PID->Pout = PID->Param.KP * (PID->Err[0] - PID->Err[1]);
            PID->Iout = PID->Param.KI *  PID->Err[0];
            PID->Dout = PID->Param.KD * (PID->Err[0] - 2.0f * PID->Err[1] + PID->Err[2]);

            if (PID->Param.Alpha > 0.0f && PID->Param.Alpha < 1.0f)
                PID->Dout = LowPassFilter1p_Update(&PID->Dout_LPF, PID->Dout);

            PID->Output += PID->Pout + PID->Iout + PID->Dout;
            VAL_LIMIT(PID->Output, -PID->Param.LimitOutput, PID->Param.LimitOutput);
        }
    }

    if (!isfinite(PID->Output))
    {
        PID->PID_Calc_Clear(PID);
        PID->ERRORHandler.Status = PID_CALC_NANINF;
        return 0.0f;
    }
    return PID->Output;
}

/* Private functions ---------------------------------------------------------*/

/**
  * @brief  加载 PID 参数
  * @param  PID: PID 控制器结构体
  * @param  Param: 参数数组 [KP, KI, KD, Alpha, Deadband, LimitIntegral, LimitOutput]
  * @retval PID_ERROR_NONE 或 PID_FAILED_INIT
  */
static PID_Status_e PID_Param_Init(PID_Info_TypeDef *PID, float Param[PID_PARAMETER_NUM])
{
    if (PID->Type == PID_Type_None || Param == NULL)
        return PID_FAILED_INIT;

    PID->Param.KP    = Param[0];
    PID->Param.KI    = Param[1];
    PID->Param.KD    = Param[2];
    PID->Param.Alpha = Param[3];
    if (PID->Param.Alpha > 0.0f && PID->Param.Alpha < 1.0f)
        LowPassFilter1p_Init(&PID->Dout_LPF, PID->Param.Alpha);

    PID->Param.Deadband      = Param[4];
    PID->Param.LimitIntegral = Param[5];
    PID->Param.LimitOutput   = Param[6];

    PID->ERRORHandler.ErrorCount = 0;

    return PID_ERROR_NONE;
}

/**
  * @brief  清零 PID 所有计算中间值
  * @param  PID: PID 控制器结构体
  */
static void PID_Calc_Clear(PID_Info_TypeDef *PID)
{
    PID->HasHistory = false;
    PID->Target = PID->Measure = 0.0f;
    PID->Dout_LPF.Initialized = false;
    memset(PID->Err, 0, sizeof(PID->Err));
    PID->Integral = 0;
    PID->Pout     = 0;
    PID->Iout     = 0;
    PID->Dout     = 0;
    PID->Output   = 0;
}

/**
  * @brief  检查并处理 PID 计算异常（NaN / Infinity）
  * @param  PID: PID 控制器结构体
  */
static void PID_ErrorHandle(PID_Info_TypeDef *PID)
{
    if (isnan(PID->Output) || isinf(PID->Output))
        PID->ERRORHandler.Status = PID_CALC_NANINF;
    else
        PID->ERRORHandler.Status = PID_ERROR_NONE;   /* 自动恢复，避免永久锁死 */
}
