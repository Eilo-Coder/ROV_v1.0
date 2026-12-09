/**
  * @file    host_task.h
  * @brief   上位机指令解析
  */
#ifndef HOST_TASK_H
#define HOST_TASK_H

#ifdef __cplusplus
extern "C" {
#endif

/**
  * @brief  上位机指令解析
  * @param  argument 未使用（CMSIS-RTOS V2 线程入口固定签名）
  * @note   由 CubeMX 的 MX_FREERTOS_Init() 创建，不要手工 osThreadNew。
  */
void HostTaskFunction(void *argument);

#ifdef __cplusplus
}
#endif

#endif /* HOST_TASK_H */
