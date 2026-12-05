/**
  * @file    move_task.h
  * @brief   四轴 PID 闭环 + 推进器混控 + DShot 输出
  */
#ifndef MOVE_TASK_H
#define MOVE_TASK_H

#ifdef __cplusplus
extern "C" {
#endif

/**
  * @brief  四轴 PID 闭环 + 推进器混控 + DShot 输出
  * @param  argument 未使用（CMSIS-RTOS V2 线程入口固定签名）
  * @note   由 CubeMX 的 MX_FREERTOS_Init() 创建，不要手工 osThreadNew。
  */
void Move_Task(void *argument);

#ifdef __cplusplus
}
#endif

#endif /* MOVE_TASK_H */
