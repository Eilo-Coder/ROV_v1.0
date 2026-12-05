/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : CRC.h
  * @brief          : CRC8 / CRC16 查表法校验模块
  ******************************************************************************
  * @attention      : 无
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef ALGORITHM_CRC_H
#define ALGORITHM_CRC_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stdint.h"
#include "stdbool.h"

/* Exported functions prototypes ---------------------------------------------*/

/** @brief 计算 CRC8 校验值 */
uint8_t Get_CRC8_Check_Sum(uint8_t *pchMessage, uint32_t dwLength, uint8_t ucCRC8);

/** @brief 验证 CRC8 校验结果 */
bool Verify_CRC8_Check_Sum(uint8_t *pchMessage, uint32_t dwLength);

/** @brief 追加 CRC8 校验值到数据末尾 */
void Append_CRC8_Check_Sum(uint8_t *pchMessage, uint32_t dwLength);

/** @brief 计算 CRC16 校验值 */
uint16_t Get_CRC16_Check_Sum(uint8_t *pchMessage, uint32_t dwLength, uint16_t wCRC);

/** @brief 验证 CRC16 校验结果 */
bool Verify_CRC16_Check_Sum(uint8_t *pchMessage, uint32_t dwLength);

/** @brief 追加 CRC16 校验值到数据末尾 */
void Append_CRC16_Check_Sum(uint8_t *pchMessage, uint32_t dwLength);

#ifdef __cplusplus
}
#endif

#endif /* ALGORITHM_CRC_H */
