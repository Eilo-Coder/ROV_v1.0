#pragma once
#include "stm32f4xx_hal.h"
#include <stdint.h>
typedef struct {struct {int Mode;} Init;} DMA_HandleTypeDef;
struct UART { DMA_HandleTypeDef *hdmarx; int gState, RxEventType; };
extern UART_HandleTypeDef huart1, huart2, huart3, huart6;
enum {HAL_OK, DMA_NORMAL, HAL_UART_STATE_READY, HAL_UART_RXEVENT_HT, HAL_UART_RXEVENT_IDLE, HAL_UART_RXEVENT_TC};
#define __HAL_DMA_DISABLE_IT(h,f) ((void)(h))
#define HAL_UART_AbortReceive(h) ((void)(h),HAL_OK)
#define HAL_UART_Transmit_IT(h,p,l) (HAL_OK)
int HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *h, uint8_t *buf, uint16_t size);
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *h, uint16_t size);
void HAL_UART_ErrorCallback(UART_HandleTypeDef *h);
