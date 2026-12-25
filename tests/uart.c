#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "usart.h"
#include "bsp_uart.h"

UART_HandleTypeDef huart1, huart2, huart3, huart6;
static uint8_t *dma;
static int fail_start;
int HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *h, uint8_t *buf, uint16_t size)
{
    assert(h == &huart6 && size == 128);
    if (fail_start) { fail_start = 0; return 1; }
    dma = buf;
    return HAL_OK;
}
static void event(unsigned size)
{
    huart6.RxEventType = size == 128 ? HAL_UART_RXEVENT_TC : HAL_UART_RXEVENT_IDLE;
    dma = NULL;
    HAL_UARTEx_RxEventCallback(&huart6, size);
}
int main(void)
{
    DMA_HandleTypeDef hdma = {.Init={DMA_NORMAL}};
    huart6.hdmarx = &hdma;
    BSP_UART_RegisterRx(BSP_UART_2);
    BSP_UART_RegisterRx(BSP_UART_6);
    uint8_t buf[512];
    unsigned sent = 0, read = 0;
    for (int i=0; i<20000; i++) {
        unsigned n = i % 2 ? (i % 127 + 1) : 128;
        assert(dma);
        for (unsigned j=0; j<n; j++) dma[j] = (uint8_t)sent++;
        if (n >= 64) {
            huart6.RxEventType = HAL_UART_RXEVENT_HT;
            HAL_UARTEx_RxEventCallback(&huart6, 64);
        }
        event(n);
        if (sent - read < 300 && i != 19999) continue;
        unsigned got;
        while ((got = BSP_UART_Read(BSP_UART_6, buf, 63))) {
            for (unsigned k=0; k<got; k++) assert(buf[k] == (uint8_t)read++);
        }
        assert(sent == read && BSP_UART_GetDropped(BSP_UART_6) == 0);
    }
    for (int k=0; k<4; k++) event(128);
    assert(g_dbg_uart_dropped[3] == 1);
    assert(BSP_UART_Read(BSP_UART_6,buf,512) == 511);
    fail_start = 1;
    event(17);
    assert(!dma && g_dbg_uart_restart_fail[3] == 1);
    assert(BSP_UART_Read(BSP_UART_6,buf,512) == 17 && dma);
    dma = NULL;
    HAL_UART_ErrorCallback(&huart6);
    assert(BSP_UART_Read(BSP_UART_6,buf,512) == 0 && dma);
    printf("PASS: UART %u bytes, overflow accounting and restart\n",sent);
}
