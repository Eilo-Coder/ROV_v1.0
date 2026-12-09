/**
  * @file    net_send_task.h
  * @brief   W5500 收发调度
  */
#ifndef NET_SEND_TASK_H
#define NET_SEND_TASK_H

#ifdef __cplusplus
extern "C" {
#endif

/**
  * @brief  W5500 收发调度
  * @param  argument 未使用（CMSIS-RTOS V2 线程入口固定签名）
  * @note   由 CubeMX 的 MX_FREERTOS_Init() 创建，不要手工 osThreadNew。
  */
void StartNetSendTaskFunction(void *argument);

#ifdef __cplusplus
}
#endif

#endif /* NET_SEND_TASK_H */
