/**
  * @file    bsp_adc.h
  * @brief   ADC1 七通道循环采集（DMA）。
  * @note    通道顺序由 CubeMX Rank 决定：
  *          [0]IN1/PA1  [1]IN2/PA2  [2]IN3/PA3  [3]IN4/PA4
  *          [4]IN11/PC1(电池)  [5]IN14/PC4  [6]IN15/PC5
  */
#ifndef BSP_ADC_H
#define BSP_ADC_H

#include <stdint.h>

#define BSP_ADC_CH_COUNT        7U  /**< ADC 采样通道数 */
#define BSP_ADC_IDX_BATTERY     4U      /* Rank5 = PC1 = BAT_ADC */
#define BSP_ADC_VREF            3.3f
#define BSP_ADC_FULL_SCALE      4095.0f /* 12 bit */
#define BSP_ADC_DIVIDER_RATIO   11.0f   /* 板上 11 倍分压 */

/** 校准并启动 DMA 循环采集。 */
void BSP_ADC_Init(void);

/** 取原始值，idx 超出范围返回 0。 */
uint16_t BSP_ADC_Raw(uint8_t idx);

/** 取电池电压（V），已折算分压比。 */
float BSP_ADC_GetBatteryVoltage(void);

/** 取指定通道的电压（V），未折算分压。 */
float BSP_ADC_GetVoltage(uint8_t idx);

#endif /* BSP_ADC_H */
