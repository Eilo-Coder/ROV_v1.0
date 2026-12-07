/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : FuzzyPID.c
  * @brief          : 二维模糊 PID 控制器实现
  * @attention      : 算法源自 KC_ROV/MDK-ARM/fuzzy_pid.c，移植时做了如下修正：
  *                   1) 头文件/实现形参名统一为 (Target, Measure)，消除调用歧义
  *                   2) kp/ki/kd 限幅字段在旧工程是死数据，本实现真正启用
  *                   3) 量化区间由固定的 ±100/±50 改为参数化（本工程按米标定）
  *                   4) 修正隶属度边界浮点误差导致的不落入问题
  *                   5) 解模糊的 Δ 归一化到 [-1,1]，ScaleKx 即为最大修正量
  ******************************************************************************
  */
/* USER CODE END Header */

#include "FuzzyPID.h"

/* ---------- 内部工具 ---------- */

static float FP_Clamp(float x, float lo, float hi)
{
    if (x > hi) { return hi; }
    if (x < lo) { return lo; }
    return x;
}

/* 把物理量线性量化到模糊论域 [-3, 3]，超范围钳位 */
static float FP_Quantize(float x, float range)
{
    float q;
    if (range <= 0.0f) { return 0.0f; }
    q = 3.0f * x / range;
    return FP_Clamp(q, -3.0f, 3.0f);
}

/* ---------- 规则表：与 KC_ROV 工程完全一致（行=e，列=ec，均 NB..PB） ---------- */

static const int8_t s_kp_rule[FP_TERMS][FP_TERMS] =
{
    {FP_PB, FP_PB, FP_PM, FP_PM, FP_PS, FP_ZO, FP_ZO},
    {FP_PB, FP_PB, FP_PM, FP_PS, FP_PS, FP_ZO, FP_NS},
    {FP_PM, FP_PM, FP_PM, FP_PS, FP_ZO, FP_NS, FP_NS},
    {FP_PM, FP_PM, FP_PS, FP_ZO, FP_NS, FP_NM, FP_NM},
    {FP_PS, FP_PS, FP_ZO, FP_NS, FP_NS, FP_NM, FP_NM},
    {FP_PS, FP_ZO, FP_NS, FP_NM, FP_NM, FP_NM, FP_NB},
    {FP_ZO, FP_ZO, FP_NM, FP_NM, FP_NM, FP_NB, FP_NB}
};

static const int8_t s_ki_rule[FP_TERMS][FP_TERMS] =
{
    {FP_NB, FP_NB, FP_NM, FP_NM, FP_NS, FP_ZO, FP_ZO},
    {FP_NB, FP_NB, FP_NM, FP_NS, FP_NS, FP_ZO, FP_ZO},
    {FP_NB, FP_NM, FP_NS, FP_NS, FP_ZO, FP_PS, FP_PS},
    {FP_NM, FP_NM, FP_NS, FP_ZO, FP_PS, FP_PM, FP_PM},
    {FP_NM, FP_NS, FP_ZO, FP_PS, FP_PS, FP_PM, FP_PB},
    {FP_ZO, FP_ZO, FP_PS, FP_PS, FP_PM, FP_PB, FP_PB},
    {FP_ZO, FP_ZO, FP_PS, FP_PM, FP_PM, FP_PB, FP_PB}
};

static const int8_t s_kd_rule[FP_TERMS][FP_TERMS] =
{
    {FP_PS, FP_NS, FP_NB, FP_NB, FP_NB, FP_NM, FP_PS},
    {FP_PS, FP_NS, FP_NB, FP_NM, FP_NM, FP_NS, FP_ZO},
    {FP_ZO, FP_NS, FP_NM, FP_NM, FP_NS, FP_NS, FP_ZO},
    {FP_ZO, FP_NS, FP_NS, FP_NS, FP_NS, FP_NS, FP_ZO},
    {FP_ZO, FP_ZO, FP_ZO, FP_ZO, FP_ZO, FP_ZO, FP_ZO},
    {FP_PB, FP_NS, FP_PS, FP_PS, FP_PS, FP_PS, FP_PB},
    {FP_PB, FP_PM, FP_PM, FP_PM, FP_PS, FP_PS, FP_PB}
};

/**
 * @brief 求 x 在 7 档三角隶属度上的两个相邻语言变量及权重
 * @param x          量化输入，已钳位到 [-3, 3]
 * @param idx        输出：[0]=左档索引 [1]=右档索引
 * @param grad       输出：[0]=左档权重 [1]=右档权重
 */
static void FP_GetMembership(float x, int idx[2], float grad[2])
{
    int i;

    /* 7 档的峰值为 -3,-2,-1,0,1,2,3，共 6 个区间 */
    for (i = 0; i < (int)FP_INTERVALS; ++i)
    {
        if (x >= (float)(i - 3) && x <= (float)(i - 2))
        {
            /* 峰值间距为 1，左权重 = 右峰 - x，右权重 = x - 左峰 */
            grad[0] = (float)(i - 2) - x;
            grad[1] = x - (float)(i - 3);
            idx[0] = i;
            idx[1] = i + 1;
            return;
        }
    }

    /* 兜底：浮点边界误差导致未落入任何区间时，钳到最近端点 */
    if (x <= -3.0f)
    {
        idx[0] = 0; idx[1] = 0;
        grad[0] = 1.0f; grad[1] = 0.0f;
    }
    else
    {
        idx[0] = (int)FP_INTERVALS; idx[1] = (int)FP_INTERVALS;
        grad[0] = 1.0f; grad[1] = 0.0f;
    }
}

/**
 * @brief 推理：取 e、ec 各两个相邻语言变量，共 4 条规则激活，
 *        按隶属度乘积加权累加到输出语言变量上，最后重心法解模糊。
 * @return 归一化修正量，范围 [-1, 1]
 */
static float FP_Infer(const int8_t rule[FP_TERMS][FP_TERMS],
                      const int e_idx[2], const float e_grad[2],
                      const int ec_idx[2], const float ec_grad[2])
{
    float sum = 0.0f;
    int i, j;

    for (i = 0; i < 2; ++i)
    {
        for (j = 0; j < 2; ++j)
        {
            /* 规则激活强度 = e 隶属度 × ec 隶属度 */
            float activation = e_grad[i] * ec_grad[j];
            /* 规则结论语言变量（NB..PB 即 -3..3），+3 转为数组索引 */
            int out_idx = (int)rule[e_idx[i]][ec_idx[j]] + 3;
            sum += activation * (float)(out_idx - 3);
        }
    }

    /* 4 条规则的激活强度之和恰为 1（e_grad 与 ec_grad 各自互补），
       故 sum 已落在 [-3, 3]；除以 3 归一化到 [-1, 1] */
    return FP_Clamp(sum / 3.0f, -1.0f, 1.0f);
}

/* ---------- 对外接口 ---------- */

void FuzzyPID_Init(FuzzyPID_t *fp, const FuzzyPID_Param_t *param)
{
    if ((fp == (FuzzyPID_t *)0) || (param == (const FuzzyPID_Param_t *)0))
    {
        return;
    }

    fp->Param = *param;
    FuzzyPID_Reset(fp);
    fp->Initialized = 1U;
}

void FuzzyPID_Reset(FuzzyPID_t *fp)
{
    if (fp == (FuzzyPID_t *)0)
    {
        return;
    }

    fp->Info.Kp          = fp->Param.BaseKp;
    fp->Info.Ki          = fp->Param.BaseKi;
    fp->Info.Kd          = fp->Param.BaseKd;
    fp->Info.Error       = 0.0f;
    fp->Info.LastError   = 0.0f;
    fp->Info.Derivative  = 0.0f;
    fp->Info.Integral    = 0.0f;
    fp->Info.Output      = 0.0f;
    fp->Info.DeltaKp     = 0.0f;
    fp->Info.DeltaKi     = 0.0f;
    fp->Info.DeltaKd     = 0.0f;
    fp->Info.Qe          = 0.0f;
    fp->Info.Qec         = 0.0f;
    fp->DFilterOutput    = 0.0f;
    fp->FirstCall        = 1U;
}

float FuzzyPID_Calculate(FuzzyPID_t *fp, float Target, float Measure)
{
    const FuzzyPID_Param_t *p;
    FuzzyPID_Info_t *info;
    int   e_idx[2], ec_idx[2];
    float e_grad[2], ec_grad[2];
    float dt;

    if ((fp == (FuzzyPID_t *)0) || (fp->Initialized == 0U))
    {
        return 0.0f;
    }

    p    = &fp->Param;
    info = &fp->Info;
    dt   = (p->Dt > 0.0f) ? p->Dt : 0.005f;

    /* ---- 1. 误差、死区、微分、积分 ---- */
    info->Error = Target - Measure;

    if (p->Deadband > 0.0f && info->Error > -p->Deadband && info->Error < p->Deadband)
    {
        info->Error = 0.0f;
    }

    /* 首帧：LastError 尚未建立，微分强行置 0，避免误差从 0 跳变产生冲击 */
    if (fp->FirstCall != 0U)
    {
        info->LastError  = info->Error;
        info->Derivative = 0.0f;
        fp->FirstCall    = 0U;
    }
    else
    {
        info->Derivative = (info->Error - info->LastError) / dt;
        info->LastError  = info->Error;
    }

    /* 微分一阶低通：y = α·y_prev + (1-α)·x */
    fp->DFilterOutput = p->DAlpha * fp->DFilterOutput + (1.0f - p->DAlpha) * info->Derivative;
    info->Derivative  = fp->DFilterOutput;

    info->Integral += info->Error * dt;
    info->Integral  = FP_Clamp(info->Integral, p->IntMin, p->IntMax);

    /* ---- 2. 量化到模糊论域 ---- */
    info->Qe  = FP_Quantize(info->Error,     p->ERange);
    info->Qec = FP_Quantize(info->Derivative, p->EcRange);

    FP_GetMembership(info->Qe,  e_idx,  e_grad);
    FP_GetMembership(info->Qec, ec_idx, ec_grad);

    /* ---- 3. 模糊推理 + 解模糊 ---- */
    info->DeltaKp = FP_Infer(s_kp_rule, e_idx, e_grad, ec_idx, ec_grad);
    info->DeltaKi = FP_Infer(s_ki_rule, e_idx, e_grad, ec_idx, ec_grad);
    info->DeltaKd = FP_Infer(s_kd_rule, e_idx, e_grad, ec_idx, ec_grad);

    /* ---- 4. 参数整定（带硬限幅，修正旧工程限幅字段失效的问题） ---- */
    info->Kp = FP_Clamp(p->BaseKp + info->DeltaKp * p->ScaleKp, p->KpMin, p->KpMax);
    info->Ki = FP_Clamp(p->BaseKi + info->DeltaKi * p->ScaleKi, p->KiMin, p->KiMax);
    info->Kd = FP_Clamp(p->BaseKd + info->DeltaKd * p->ScaleKd, p->KdMin, p->KdMax);

    /* ---- 5. PID 输出 ---- */
    info->Output = info->Kp * info->Error
                 + info->Ki * info->Integral
                 + info->Kd * info->Derivative;
    info->Output = FP_Clamp(info->Output, p->OutMin, p->OutMax);

    return info->Output;
}
