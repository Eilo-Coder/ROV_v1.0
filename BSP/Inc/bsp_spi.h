/**
  * @file    bsp_spi.h
  * @brief   SPI 阻塞式收发：SPI1=BMI088(+IST8310? 否，IST8310 走 I2C1)，SPI2=W5500。
  * @note    SPI1: Mode3, 5.25 MBits/s, 软片选 PC14/PC15
  *          SPI2: Mode0, 2.625 MBits/s, 软片选 PB12
  */
#ifndef BSP_SPI_H
#define BSP_SPI_H

#include <stdint.h>

#define BSP_SPI_TIMEOUT_MS      1U    /**< SPI 操作超时（ms）：8字节@5.25MHz约15us，1ms足够且不会长阻塞 */

/** 初始化标记（CubeMX 已完成硬件初始化，这里只做状态复位）。 */
void BSP_SPI_Init(void);

/** SPI1 单字节全双工收发（BMI088）。 */
uint8_t BSP_SPI1_Transfer(uint8_t tx);

/** SPI1 连续收发（BMI088 多字节读）。 */
void BSP_SPI1_TransmitReceive(const uint8_t *tx, uint8_t *rx, uint16_t len);

/** SPI2 单字节全双工收发（W5500）。 */
uint8_t BSP_SPI2_Transfer(uint8_t tx);

/** SPI2 连续收发（W5500）。 */
void BSP_SPI2_TransmitReceive(const uint8_t *tx, uint8_t *rx, uint16_t len);

#endif /* BSP_SPI_H */
