/**
  * @file    imu_task.h
  * @brief   BMI088 六轴采样 + AHRS 姿态解算
  */
#ifndef IMU_TASK_H
#define IMU_TASK_H

#ifdef __cplusplus
extern "C" {
#endif

/**
  * @brief  BMI088 六轴采样 + AHRS 姿态解算
  * @param  argument 未使用（CMSIS-RTOS V2 线程入口固定签名）
  * @note   由 CubeMX 的 MX_FREERTOS_Init() 创建，不要手工 osThreadNew。
  */
void ImuTaskFunction(void *argument);

#ifdef __cplusplus
}
#endif

#endif /* IMU_TASK_H */
