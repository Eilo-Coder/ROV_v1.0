/**
  * @file    bsp_pwm.c
  * @brief   PWM 输出实现。
  */
#include "bsp_pwm.h"
#include "tim.h"

void BSP_PWM_Init(void)
{
    (void)HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1);
    (void)HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_2);
    (void)HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_3);
    (void)HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_4);

    (void)HAL_TIM_PWM_Start(&htim9, TIM_CHANNEL_1);
    (void)HAL_TIM_PWM_Start(&htim9, TIM_CHANNEL_2);

    (void)HAL_TIM_PWM_Start(&htim12, TIM_CHANNEL_1);
    (void)HAL_TIM_PWM_Start(&htim12, TIM_CHANNEL_2);

    /* 加热通道（TIM5_CH1 / PA0），初始 0 占空比 */
    (void)HAL_TIM_PWM_Start(&htim5, TIM_CHANNEL_1);
    __HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_1, 0U);

    for (uint8_t i = 0U; i < BSP_SERVO_COUNT; i++)
    {
        BSP_PWM_SetServo(i, BSP_SERVO_MID_US);
    }
}

void BSP_PWM_SetServo(uint8_t ch, uint16_t us)
{
    if (us < BSP_SERVO_MIN_US) { us = BSP_SERVO_MIN_US; }
    if (us > BSP_SERVO_MAX_US) { us = BSP_SERVO_MAX_US; }

    switch (ch)
    {
        case 0U: __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, us); break;
        case 1U: __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_2, us); break;
        case 2U: __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, us); break;
        case 3U: __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_4, us); break;
        case 4U: __HAL_TIM_SET_COMPARE(&htim9, TIM_CHANNEL_1, us); break;
        case 5U: __HAL_TIM_SET_COMPARE(&htim9, TIM_CHANNEL_2, us); break;
        default: break;
    }
}

void BSP_PWM_SetLight(uint8_t ch, uint8_t percent)
{
    if (percent > 100U) { percent = 100U; }
    uint32_t ccr = ((uint32_t)htim12.Init.Period + 1U) * percent / 100U;

    switch (ch)
    {
        case 0U: __HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_1, ccr); break;
        case 1U: __HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_2, ccr); break;
        default: break;
    }
}

void BSP_PWM_SetHeater(uint16_t duty)
{
    if (duty > (uint16_t)htim5.Init.Period) { duty = (uint16_t)htim5.Init.Period; }
    __HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_1, duty);
}
