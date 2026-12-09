/**
  * @file    remote_task.h
  * @brief   SBUS / 485 遥控帧解析
  */
#ifndef REMOTE_TASK_H
#define REMOTE_TASK_H

#ifdef __cplusplus
extern "C" {
#endif

/**
  * @brief  SBUS / 485 遥控帧解析
  * @param  argument 未使用（CMSIS-RTOS V2 线程入口固定签名）
  * @note   由 CubeMX 的 MX_FREERTOS_Init() 创建，不要手工 osThreadNew。
  */
void RemoteTaskFunction(void *argument);

#ifdef __cplusplus
}
#endif

#endif /* REMOTE_TASK_H */
