/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : FuzzyPID.h
  * @brief          : 二维模糊 PID 控制器（Mamdani 推理 + 重心法解模糊）
  * @attention      : 纯算法层：不依赖 HAL / RTOS / 工程配置，便于主机侧独立验算。
  *                   量化区间按定深工作范围（0.5~8.0 m）标定。
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef ALGORITHM_FUZZY_PID_H
#define ALGORITHM_FUZZY_PID_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* ---------- 模糊语言变量：7 档，索引 0..6 ---------- */
#define FP_NB  ((int8_t)(-3))  /**< 负大语言变量 */
#define FP_NM  ((int8_t)(-2))  /**< 负中语言变量 */
#define FP_NS  ((int8_t)(-1))  /**< 负小语言变量 */
#define FP_ZO  ((int8_t)  0)  /**< 零语言变量 */
#define FP_PS  ((int8_t)  1)  /**< 正小语言变量 */
#define FP_PM  ((int8_t)  2)  /**< 正中语言变量 */
#define FP_PB  ((int8_t)  3)  /**< 正大语言变量 */

#define FP_TERMS     7U  /**< 语言变量档数 */
#define FP_INTERVALS (FP_TERMS - 1U)  /**< 量化区间数（档数 - 1） */

/** @brief 模糊 PID 参数（基础增益 + 整定步长 + 限幅 + 量化区间） */
typedef struct
{
    /* 基础 PID 增益（未加模糊修正前的值） */
    float BaseKp;  /**< 基础比例增益 */
    float BaseKi;  /**< 基础积分增益 */
    float BaseKd;  /**< 基础微分增益 */

    /* 模糊修正步长：Kx = BaseKx + ΔKx * ScaleKx
       注意 ΔKx 已归一化到 [-1, 1]（见 .c 解模糊），ScaleKx 直接是最大修正量 */
    float ScaleKp;  /**< 比例增益最大修正量 */
    float ScaleKi;  /**< 积分增益最大修正量 */
    float ScaleKd;  /**< 微分增益最大修正量 */

    /* 增益硬限幅（防止模糊推理把参数推到不稳定区） */
    float KpMin; float KpMax;
    float KiMin; float KiMax;
    float KdMin; float KdMax;

    /* 输出与积分限幅 */
    float OutMin; float OutMax;
    float IntMin; float IntMax;

    /* 死区与微分低通系数 */
    float Deadband;  /**< 死区阈值 */
    float DAlpha;         /* 0~1，越大越平滑 */

    /* 量化区间：误差 e 与误差变化率 ec 的满量程（绝对值） */
    float ERange;         /* 例：2.0f 表示 ±2.0 m */
    float EcRange;        /* 例：0.5f 表示 ±0.5 m/s */

    float Dt;             /* 控制周期，秒 */
} FuzzyPID_Param_t;

/** @brief 模糊 PID 运行状态 */
typedef struct
{
    /* PID 内部量 */
    float Kp, Ki, Kd;     /* 当前生效增益（含模糊修正） */
    float Error;  /**< 本拍误差 */
    float LastError;  /**< 上一拍误差 */
    float Derivative;  /**< 微分项输出 */
    float Integral;  /**< 积分累积量 */
    float Output;  /**< 控制器输出 */

    /* 模糊推理中间量（调试观察用） */
    float DeltaKp;        /* 归一化 [-1, 1] */
    float DeltaKi;  /**< 积分增益修正量 */
    float DeltaKd;  /**< 微分增益修正量 */
    float Qe;             /* 量化后误差 [-3, 3] */
    float Qec;            /* 量化后误差变化率 [-3, 3] */
} FuzzyPID_Info_t;

/** @brief 模糊 PID 控制器实例 */
typedef struct
{
    FuzzyPID_Param_t Param;
    FuzzyPID_Info_t  Info;
    float            DFilterOutput;   /* 微分低通历史值 */
    uint8_t          Initialized;  /**< 初始化完成标志 */
    uint8_t          FirstCall;       /* 首帧标志：避免误差从 0 跳变产生微分冲击 */
} FuzzyPID_t;

/* ---------- 接口 ---------- */

/**
 * @brief 初始化控制器。内部会复制参数并置零所有状态。
 * @param fp    控制器实例
 * @param param 参数（按值传入，调用后可释放）
 */
void FuzzyPID_Init(FuzzyPID_t *fp, const FuzzyPID_Param_t *param);

/**
 * @brief 单次模糊 PID 计算，参数顺序为 (Target, Measure)。
 * @param fp      控制器实例
 * @param Target  目标值（米）
 * @param Measure 测量值（米）
 * @return 控制输出（已限幅）
 */
float FuzzyPID_Calculate(FuzzyPID_t *fp, float Target, float Measure);

/** @brief 清空积分/微分/滤波历史（模式切换或停机时调用，避免窜动） */
void FuzzyPID_Reset(FuzzyPID_t *fp);

#ifdef __cplusplus
}
#endif

#endif /* ALGORITHM_FUZZY_PID_H */
