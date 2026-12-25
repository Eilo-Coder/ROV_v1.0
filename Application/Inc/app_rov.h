/**
  * @file    app_rov.h
  * @brief   全局运行状态对象的读写接口（带互斥保护）。
  */
#ifndef APP_ROV_H
#define APP_ROV_H

#include "app_types.h"

/* 各任务最后一次有效发布的系统 tick。由对应任务更新，MoveTask 独立检查。 */
typedef struct
{
    uint32_t imu, pressure, host, sbus, ano, control, command, move;
} RovHealth_t;
extern volatile RovHealth_t g_rov_health;

/** 初始化全局状态；在调度器启动前调用。 */
void App_RovInit(void);

/** 取全局状态可写指针。调用方必须成对使用 App_RovLock/App_RovUnlock。 */
RovStatus_t *App_RovGet(void);

/** 读取 Status 位掩码快照。 */
uint16_t App_RovGetStatus(void);

/** 置位状态位（StatusType_e 组合）。 */
void App_RovSetStatus(uint16_t status);

/** 清除状态位（StatusType_e 组合）。 */
void App_RovResetStatus(uint16_t status);

/** 写告警位（WarningType_e 组合）。 */
void App_RovSetWarning(uint8_t warning);

/** 加锁/解锁（不可在中断中使用）。 */
void App_RovLock(void);
void App_RovUnlock(void);

#endif /* APP_ROV_H */
