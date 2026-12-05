/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : bsp_dwt.c
  * @brief          : DWT 周期计数器实现（时间线 / 阻塞延时 / 耗时测量）
  ******************************************************************************
  * @attention      : 无
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "bsp_dwt.h"
#include "stm32f405xx.h"

/* Private variables ---------------------------------------------------------*/
static DWT_Time_Typedef SysTime;          /* 系统时间线（s + ms + us）        */
static uint32_t CPU_FREQ_Hz;              /* CPU 频率，单位 Hz                */
static uint32_t CPU_FREQ_Hz_ms;           /* CPU 每毫秒周期数                 */
static uint32_t CPU_FREQ_Hz_us;           /* CPU 每微秒周期数                 */
static uint32_t CYCCNT_RountCount;        /* CYCCNT 溢出次数                  */
static uint32_t CYCCNT_LAST;              /* 上一次读取的 CYCCNT 值           */
static uint64_t CYCCNT64;                  /* 扩展后的 64 位周期计数          */

/* Private functions ---------------------------------------------------------*/

/**
  * @brief  处理 DWT CYCCNT 溢出，将 32 位计数器扩展为 64 位
  * @note   在溢出周期内至少需要被调用一次
  *         550MHz 下溢出周期约 7.8s（2^32 / 550e6）
  */
static void DWT_CNT_Update(void)
{
    static volatile uint8_t bit_locker = 0;

    if (!bit_locker)
    {
        bit_locker = 1;

        volatile uint32_t cnt_now = DWT->CYCCNT;
        if (cnt_now < CYCCNT_LAST)
            CYCCNT_RountCount++;

        CYCCNT_LAST = cnt_now;
        bit_locker = 0;
    }
}

/* Public functions ----------------------------------------------------------*/

/**
  * @brief  初始化 DWT 周期计数器
  * @param  CPU_Freq_mHz: CPU 频率，单位 MHz（如 STM32H723 填 550）
  */
void BSP_DWT_Init(uint32_t CPU_Freq_mHz)
{
    /* 使能 DWT 外设 */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;

    /* 清零 CYCCNT */
    DWT->CYCCNT = (uint32_t)0u;

    /* 使能 CYCCNT 计数 */
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    /* 保存 CPU 频率相关的各级分频值 */
    CPU_FREQ_Hz = CPU_Freq_mHz * 1000000;
    CPU_FREQ_Hz_ms = CPU_FREQ_Hz / 1000;
    CPU_FREQ_Hz_us = CPU_FREQ_Hz / 1000000;
    CYCCNT_RountCount = 0;

    DWT_CNT_Update();
}

/**
  * @brief  更新系统时间线（将 32 位 CYCCNT 扩展为 s/ms/us）
  * @note   Timeline 函数会自动调用，无需手动调用
  *         若长时间（>7.8s @ 550MHz）未调用任何 timeline 函数，
  *         需手动调用本函数防止溢出丢失
  */
void DWT_SysTimeUpdate(void)
{
    volatile uint32_t cnt_now = DWT->CYCCNT;
    static uint64_t CNT_TEMP1, CNT_TEMP2, CNT_TEMP3;

    DWT_CNT_Update();

    CYCCNT64 = (uint64_t)CYCCNT_RountCount * (uint64_t)UINT32_MAX + (uint64_t)cnt_now;
    CNT_TEMP1 = CYCCNT64 / CPU_FREQ_Hz;
    CNT_TEMP2 = CYCCNT64 - CNT_TEMP1 * CPU_FREQ_Hz;
    SysTime.s = CNT_TEMP1;
    SysTime.ms = CNT_TEMP2 / CPU_FREQ_Hz_ms;
    CNT_TEMP3 = CNT_TEMP2 - SysTime.ms * CPU_FREQ_Hz_ms;
    SysTime.us = CNT_TEMP3 / CPU_FREQ_Hz_us;
}

/**
  * @brief  获取当前时间线，单位秒（float）
  */
float DWT_GetTimeline_s(void)
{
    DWT_SysTimeUpdate();
    return SysTime.s + SysTime.ms * 0.001f + SysTime.us * 0.000001f;
}

/**
  * @brief  获取当前时间线，单位毫秒（float）
  */
float DWT_GetTimeline_ms(void)
{
    DWT_SysTimeUpdate();
    return SysTime.s * 1000.0f + SysTime.ms + SysTime.us * 0.001f;
}

/**
  * @brief  获取当前时间线，单位微秒（uint64_t）
  */
uint64_t DWT_GetTimeline_us(void)
{
    DWT_SysTimeUpdate();
    return SysTime.s * 1000000ULL + SysTime.ms * 1000ULL + SysTime.us;
}

/**
  * @brief  获取两次调用之间的时间间隔，单位秒（float）
  * @param  cnt_last: 调用者维护的 static uint32_t 指针
  * @retval 时间间隔，单位秒
  * @usage
  *   static uint32_t cnt;
  *   float dt = DWT_GetDeltaT(&cnt);  // 首次返回 0，之后返回距上次调用的时间
  */
float DWT_GetDeltaT(uint32_t *cnt_last)
{
    volatile uint32_t cnt_now = DWT->CYCCNT;
    float dt = (float)(cnt_now - *cnt_last) / (float)CPU_FREQ_Hz;
    *cnt_last = cnt_now;

    DWT_CNT_Update();

    return dt;
}

/**
  * @brief  获取两次调用之间的时间间隔，单位秒（double，精度更高）
  */
double DWT_GetDeltaT64(uint32_t *cnt_last)
{
    volatile uint32_t cnt_now = DWT->CYCCNT;
    double dt = (double)(cnt_now - *cnt_last) / (double)CPU_FREQ_Hz;
    *cnt_last = cnt_now;

    DWT_CNT_Update();

    return dt;
}

/**
  * @brief  阻塞延时，单位秒
  * @note   可在 __disable_irq() / __enable_irq() 临界区内使用，
  *         不依赖任何中断
  */
void DWT_Delay(float Delay)
{
    uint32_t tickstart = DWT->CYCCNT;
    float wait = Delay;

    while ((float)(DWT->CYCCNT - tickstart) < wait * (float)CPU_FREQ_Hz);
}

/**
  * @brief  微秒级阻塞延时
  */
void DWT_Delay_us(uint32_t us)
{
    uint32_t tickstart = DWT->CYCCNT;
    uint32_t wait = us * CPU_FREQ_Hz_us;

    while ((DWT->CYCCNT - tickstart) < wait)
        ;
}

/**
  * @brief  毫秒级阻塞延时
  */
void DWT_Delay_ms(uint32_t ms)
{
    DWT_Delay_us(ms * 1000);
}
