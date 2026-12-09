/**
  * @file    ano_receive_task.h
  * @brief   ANO 协议接收与解码
  */
#ifndef ANO_RECEIVE_TASK_H
#define ANO_RECEIVE_TASK_H

#ifdef __cplusplus
extern "C" {
#endif

/**
  * @brief  ANO 协议接收与解码
  * @param  argument 未使用（CMSIS-RTOS V2 线程入口固定签名）
  * @note   由 CubeMX 的 MX_FREERTOS_Init() 创建，不要手工 osThreadNew。
  */
void AnoReceiveTaskFunction(void *argument);

#ifdef __cplusplus
}
#endif

#endif /* ANO_RECEIVE_TASK_H */
