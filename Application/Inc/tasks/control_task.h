/**
  * @file    control_task.h
  * @brief   输入汇聚与模式仲裁（全系统主干枢纽）
  */
#ifndef CONTROL_TASK_H
#define CONTROL_TASK_H

#ifdef __cplusplus
extern "C" {
#endif

/**
  * @brief  输入汇聚与模式仲裁（全系统主干枢纽）
  * @param  argument 未使用（CMSIS-RTOS V2 线程入口固定签名）
  * @note   由 CubeMX 的 MX_FREERTOS_Init() 创建，不要手工 osThreadNew。
  */
void ControlTask_Function(void *argument);

#ifdef __cplusplus
}
#endif

#endif /* CONTROL_TASK_H */
