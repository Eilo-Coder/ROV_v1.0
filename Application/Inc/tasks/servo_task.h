/**
  * @file    servo_task.h
  * @brief   6 路舵机 PWM 输出
  */
#ifndef SERVO_TASK_H
#define SERVO_TASK_H

#ifdef __cplusplus
extern "C" {
#endif

/**
  * @brief  6 路舵机 PWM 输出
  * @param  argument 未使用（CMSIS-RTOS V2 线程入口固定签名）
  * @note   由 CubeMX 的 MX_FREERTOS_Init() 创建，不要手工 osThreadNew。
  */
void ServoTaskFunction(void *argument);

#ifdef __cplusplus
}
#endif

#endif /* SERVO_TASK_H */
