/**
  * @file    ano_write_task.h
  * @brief   ANO 参数写入 Flash（低优先级）
  */
#ifndef ANO_WRITE_TASK_H
#define ANO_WRITE_TASK_H

#ifdef __cplusplus
extern "C" {
#endif

/**
  * @brief  ANO 参数写入 Flash（低优先级）
  * @param  argument 未使用（CMSIS-RTOS V2 线程入口固定签名）
  * @note   由 CubeMX 的 MX_FREERTOS_Init() 创建，不要手工 osThreadNew。
  */
void AnoWriteTaskFunction(void *argument);

#ifdef __cplusplus
}
#endif

#endif /* ANO_WRITE_TASK_H */
