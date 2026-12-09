/**
  * @file    ledout_task.h
  * @brief   2 路探照灯 PWM
  */
#ifndef LEDOUT_TASK_H
#define LEDOUT_TASK_H

#ifdef __cplusplus
extern "C" {
#endif

/**
  * @brief  2 路探照灯 PWM
  * @param  argument 未使用（CMSIS-RTOS V2 线程入口固定签名）
  * @note   由 CubeMX 的 MX_FREERTOS_Init() 创建，不要手工 osThreadNew。
  */
void LedOutTaskFunction(void *argument);

#ifdef __cplusplus
}
#endif

#endif /* LEDOUT_TASK_H */
