/**
  * @file    bsp_pwm.h
  * @brief   PWM 输出：6 路舵机、2 路探照灯、1 路加热。
  * @note    定时器分配（1 tick = 1 us，ARR=19999 → 50 Hz）：
  *          TIM4_CH1~CH4 = PD12~PD15 舵机 0~3   (PSC=83 @84MHz)
  *          TIM9_CH1~CH2 = PE5/PE6   舵机 4~5   (PSC=167 @168MHz)
  *          TIM12_CH1~CH2 = PB14/PB15 探照灯 0~1 (100 Hz)
  *          TIM5_CH1 = PA0            BMI088 加热 (84 kHz)
  */
#ifndef BSP_PWM_H
#define BSP_PWM_H

#include <stdint.h>

#define BSP_SERVO_COUNT         6U  /**< 舵机路数 */
#define BSP_LIGHT_COUNT         2U  /**< 灯光路数 */
#define BSP_SERVO_MIN_US        500U  /**< 舵机最小脉宽（us） */
#define BSP_SERVO_MID_US        1500U  /**< 舵机中位脉宽（us） */
#define BSP_SERVO_MAX_US        2500U  /**< 舵机最大脉宽（us） */

/** 启动全部 PWM 通道。 */
void BSP_PWM_Init(void);

/**
  * @brief 设置舵机脉宽。
  * @param ch 0~5（0~3 走 TIM4，4~5 走 TIM9）
  * @param us 500~2500，超范围自动钳位
  */
void BSP_PWM_SetServo(uint8_t ch, uint16_t us);

/**
  * @brief 设置探照灯亮度。
  * @param ch 0~1
  * @param percent 0~100
  */
void BSP_PWM_SetLight(uint8_t ch, uint8_t percent);

/** 设置加热功率，duty 0~1000（对应 TIM5 CH1 的 CCR）。 */
void BSP_PWM_SetHeater(uint16_t duty);

#endif /* BSP_PWM_H */
