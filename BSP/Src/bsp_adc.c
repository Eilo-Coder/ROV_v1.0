/**
  * @file    bsp_adc.c
  * @brief   ADC1 七通道 DMA 循环采集实现。
  */
#include "bsp_adc.h"
#include "adc.h"

/* DMA 目标缓冲：必须位于 DMA 可达的主 SRAM（不要放 CCM） */
static volatile uint16_t s_adc_dma[BSP_ADC_CH_COUNT];

void BSP_ADC_Init(void)
{
    /* 本版本 F4 HAL 已把 ADC 自校准内置在 HAL_ADC_Init()/使能流程中，
       没有独立的 HAL_ADCEx_Calibration_Start（那是 F1/F3/H7 的接口），故直接启动。 */
    /* 只轮询循环缓冲，不需要每 3/4 次转换都进一次中断。保留 DMA 错误中断。 */
    if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)s_adc_dma, BSP_ADC_CH_COUNT) == HAL_OK)
    {
        __HAL_DMA_DISABLE_IT(hadc1.DMA_Handle, DMA_IT_HT | DMA_IT_TC);
    }
}

uint16_t BSP_ADC_Raw(uint8_t idx)
{
    return (idx < BSP_ADC_CH_COUNT) ? s_adc_dma[idx] : 0U;
}

float BSP_ADC_GetVoltage(uint8_t idx)
{
    return (float)BSP_ADC_Raw(idx) * BSP_ADC_VREF / BSP_ADC_FULL_SCALE;
}

float BSP_ADC_GetBatteryVoltage(void)
{
    return BSP_ADC_GetVoltage(BSP_ADC_IDX_BATTERY) * BSP_ADC_DIVIDER_RATIO;
}
