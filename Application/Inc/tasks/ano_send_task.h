/**
  * @file    ano_send_task.h
  * @brief   ANO 遥测组帧与发送
  */
#ifndef ANO_SEND_TASK_H
#define ANO_SEND_TASK_H

#ifdef __cplusplus
extern "C" {
#endif

/**
  * @brief  ANO 遥测组帧与发送
  * @param  argument 未使用（CMSIS-RTOS V2 线程入口固定签名）
  * @note   由 CubeMX 的 MX_FREERTOS_Init() 创建，不要手工 osThreadNew。
  */
void AnoSendTaskFunction(void *argument);

#ifdef __cplusplus
}
#endif

#endif /* ANO_SEND_TASK_H */
