/**
  * @file    bsp_can.h
  * @brief   CAN1（bxCAN，1 Mbps）收发。
  * @note    PD0=CAN1_RX、PD1=CAN1_TX，PSC=3/BS1=6/BS2=7 → 1 Mbps。
  *          滤波器在初始化中配置为全通过，业务层可按 ID 再筛。
  */
#ifndef BSP_CAN_H
#define BSP_CAN_H

#include <stdint.h>

#define BSP_CAN_MAX_DLC         8U  /**< CAN 帧最大数据长度（字节） */

/** 启动 CAN1 并配置全通过滤波器。 */
void BSP_CAN_Init(void);

/**
  * @brief 发送一帧标准帧。
  * @return 0 成功，负值失败
  */
int8_t BSP_CAN_Send(uint32_t id, const uint8_t *data, uint8_t len);

/**
  * @brief 非阻塞接收一帧。
  * @return 1 收到；0 无数据
  */
uint8_t BSP_CAN_Receive(uint32_t *id, uint8_t *data, uint8_t *len);

#endif /* BSP_CAN_H */
