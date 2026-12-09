/**
  * @file    pressure_task.h
  * @brief   MS5837 深度与水温采集
  */
#ifndef PRESSURE_TASK_H
#define PRESSURE_TASK_H

#ifdef __cplusplus
extern "C" {
#endif

/**
  * @brief  MS5837 深度与水温采集
  * @param  argument 未使用（CMSIS-RTOS V2 线程入口固定签名）
  * @note   由 CubeMX 的 MX_FREERTOS_Init() 创建，不要手工 osThreadNew。
  */
void PressureTaskFunction(void *argument);

#ifdef __cplusplus
}
#endif

#endif /* PRESSURE_TASK_H */
