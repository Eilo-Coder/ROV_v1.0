/**
  * @file    led_task.h
  * @brief   运行状态指示（心跳 / 告警）
  */
#ifndef LED_TASK_H
#define LED_TASK_H

#ifdef __cplusplus
extern "C" {
#endif

/**
  * @brief  运行状态指示（心跳 / 告警）
  * @param  argument 未使用（CMSIS-RTOS V2 线程入口固定签名）
  * @note   由 CubeMX 的 MX_FREERTOS_Init() 创建，不要手工 osThreadNew。
  */
void LedTaskFunction(void *argument);

#ifdef __cplusplus
}
#endif

#endif /* LED_TASK_H */
