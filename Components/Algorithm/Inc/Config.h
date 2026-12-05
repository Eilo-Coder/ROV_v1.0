/**
  ******************************************************************************
  * @file           : Config.h
  * @brief          : Algorithm 组件的公共基础类型
  * @note           : Algorithm 下 LPF / PID / RLS / Kalman_Filter 四个头文件都 include 本文件。
  *                   这里**只提供基础类型**（bool / int*_t / size_t），不引入 CMSIS-DSP。
  *
  *                   ⚠️ Kalman_Filter.h / RLS.h 另外自己 include 了 arm_math.h，
  *                   Quaternion.c 也用到 CMSIS-DSP——那些文件目前仍未编入构建。
  *                   本文件故意不 include arm_math.h，这样放开 LPF.c / PID.c 编译时
  *                   不会因为缺 CMSIS-DSP 而失败。
  ******************************************************************************
  */

#ifndef ALGORITHM_CONFIG_H
#define ALGORITHM_CONFIG_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

/* Defines -------------------------------------------------------------------*/

/** @brief 浮点运算的默认精度限定（与原工程保持一致） */
#define ALGORITHM_FLOAT_EPSILON    1e-6f

#ifdef __cplusplus
}
#endif

#endif /* ALGORITHM_CONFIG_H */
