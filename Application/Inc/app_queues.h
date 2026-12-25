/**
  * @file    app_queues.h
  * @brief   队列与互斥锁句柄的对外声明。
  * @note    句柄由 CubeMX 在 freertos.c 的 MX_FREERTOS_Init() 中创建，
  *          任务里**不要**再调用 osMessageQueueNew，否则句柄被覆盖、堆泄漏。
  *          仅深度为 1 的邮箱可用 xQueueOverwrite。多项队列按 FIFO 收发。
  */
#ifndef APP_QUEUES_H
#define APP_QUEUES_H

#include "cmsis_os2.h"

/* ---------- 主干 ---------- */
extern osMessageQueueId_t ImuMessageQueueHandle;        /* 1 × 16  */
extern osMessageQueueId_t PressureMessageQueueHandle;   /* 1 × 16  */
extern osMessageQueueId_t RovControlQueueHandle;        /* 1 × 52  */
extern osMessageQueueId_t RovStatusQueueHandle;         /* 1 × 80  */

/* ---------- 输入源 ---------- */
extern osMessageQueueId_t SbusMessageQueueHandle;       /* 1 × 34  */
extern osMessageQueueId_t AnoRemoteRxQueueHandle;       /* 1 × 32  */
extern osMessageQueueId_t RadarMessageQueueHandle;      /* 1 × 16  */

/* ---------- 串口原始帧 ---------- */
extern osMessageQueueId_t Usart1QueueHandle;            /* 1 × 201 */
extern osMessageQueueId_t Usart2QueueHandle;            /* 3 × 201 */
extern osMessageQueueId_t Usart3QueueHandle;            /* 3 × 201 */
extern osMessageQueueId_t Usart6QueueHandle;            /* 3 × 201 */

/* 姿态和高度两帧合并成一次串口发送。匹配 CubeMX 中的 130 字节队列项。 */
typedef struct {
    uint16_t len;
    uint8_t data[128];
} AnoTxPacket_t;
_Static_assert(sizeof(AnoTxPacket_t) == 130U, "netAnoTxQueue item size");

/* ---------- 网络 TX ---------- */
extern osMessageQueueId_t netAnoTxQueueHandle;          /* 5 × 130 */
extern osMessageQueueId_t netRemoteTxQueueHandle;       /* 5 × 130 */
extern osMessageQueueId_t netSdk1TxQueueHandle;         /* 5 × 130 */
extern osMessageQueueId_t netSdk2TxQueueHandle;         /* 5 × 130 */
extern osMessageQueueId_t netGroundTxQueueHandle;       /* 5 × 130 */

/* ---------- 网络 RX ---------- */
extern osMessageQueueId_t netAnoRxQueueRXHandle;        /* 2 × 520 */
extern osMessageQueueId_t netSdk1RxQueueRXHandle;       /* 2 × 520 */
extern osMessageQueueId_t netRemoteRxQueueRXHandle;     /* 2 × 520 */
extern osMessageQueueId_t netSdk2RxQueueRXHandle;       /* 2 × 520 */
extern osMessageQueueId_t netGroundRxQueueRXHandle;     /* 2 × 520 */

/* ---------- 互斥锁 ---------- */
extern osMutexId_t pid_mutexHandle;   /* 保护 PID 参数在线修改 */
extern osMutexId_t wiz_mutexHandle;   /* 保护 W5500 访问与共享缓冲 */

#endif /* APP_QUEUES_H */
