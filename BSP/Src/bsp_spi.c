/**
  * @file    bsp_spi.c
  * @brief   SPI 阻塞式收发实现（与 CubeMX 的 Mode3/Mode0 配置配套）。
  */
#include "bsp_spi.h"
#include "spi.h"

void BSP_SPI_Init(void)
{
    /* 硬件参数由 CubeMX 的 MX_SPI1_Init / MX_SPI2_Init 完成，这里无需重复配置 */
}

uint8_t BSP_SPI1_Transfer(uint8_t tx)
{
    uint8_t rx = 0xFFU;
    (void)HAL_SPI_TransmitReceive(&hspi1, &tx, &rx, 1U, BSP_SPI_TIMEOUT_MS);
    return rx;
}

void BSP_SPI1_TransmitReceive(const uint8_t *tx, uint8_t *rx, uint16_t len)
{
    if ((tx == NULL) || (rx == NULL) || (len == 0U)) { return; }
    (void)HAL_SPI_TransmitReceive(&hspi1, (uint8_t *)tx, rx, len, BSP_SPI_TIMEOUT_MS);
}

uint8_t BSP_SPI2_Transfer(uint8_t tx)
{
    uint8_t rx = 0xFFU;
    (void)HAL_SPI_TransmitReceive(&hspi2, &tx, &rx, 1U, BSP_SPI_TIMEOUT_MS);
    return rx;
}

void BSP_SPI2_TransmitReceive(const uint8_t *tx, uint8_t *rx, uint16_t len)
{
    if ((tx == NULL) || (rx == NULL) || (len == 0U)) { return; }
    (void)HAL_SPI_TransmitReceive(&hspi2, (uint8_t *)tx, rx, len, BSP_SPI_TIMEOUT_MS);
}
