/* DMA Normal 模式。IDLE 和满缓冲共用 HAL 回调，ISR 不做协议解析。 */
#include "bsp_uart.h"
#include "usart.h"
#include <stddef.h>
#include <string.h>

/* 环形缓冲大小必须是 2 的幂，否则下面的掩码运算不成立 */
_Static_assert((BSP_UART_RX_RING_SIZE & (BSP_UART_RX_RING_SIZE - 1U)) == 0U,
               "BSP_UART_RX_RING_SIZE 必须是 2 的幂");

#define RING_MASK   (BSP_UART_RX_RING_SIZE - 1U)

/* ---------------------------- 内部状态 ---------------------------- */

typedef struct
{
    uint8_t           dma_buf[BSP_UART_RX_DMA_SIZE];  /**< DMA NORMAL 写入的落地缓冲      */
    uint8_t           ring[BSP_UART_RX_RING_SIZE];    /**< 环形缓冲：ISR 写 head，任务读 tail */
    volatile uint16_t head;                            /**< ISR 写入位置（下一个字节的落点）   */
    volatile uint16_t tail;                            /**< 任务读取位置                        */
    volatile uint32_t dropped;                         /**< 环满丢弃的字节数（诊断用）          */
    uint32_t          rx_total;                        /**< 累计搬走的字节数（诊断用）          */
    volatile uint8_t  retry;
    uint8_t           ready;                           /**< 1 = 该口已完成注册                  */
    uint8_t           txbuf[BSP_UART_TX_MAX];          /**< 发送缓冲，发完前必须保持有效        */
} BSP_UartPort_t;

volatile uint32_t g_dbg_uart_restart_fail[BSP_UART_PORT_COUNT];
static BSP_UartPort_t s_port[BSP_UART_PORT_COUNT];

/* ---- 调试镜像（全局，watch 用，不参与任何业务逻辑） -------------------------- */

uint32_t g_dbg_uart_idle[BSP_UART_PORT_COUNT];    /**< 每口 IDLE 回调累计次数 */
uint32_t g_dbg_uart_err[BSP_UART_PORT_COUNT];     /**< 每口串口错误回调累计次数 */
uint32_t g_dbg_uart_rxbytes[BSP_UART_PORT_COUNT]; /**< 每口累计收到的字节数 */
uint16_t g_dbg_uart_head[BSP_UART_PORT_COUNT];    /**< 每口环形缓冲写指针镜像 */
uint16_t g_dbg_uart_tail[BSP_UART_PORT_COUNT];    /**< 每口环形缓冲读指针镜像 */
uint32_t g_dbg_uart_dropped[BSP_UART_PORT_COUNT]; /**< 每口环满丢弃字节数镜像 */
uint16_t g_dbg_uart_lastlen[BSP_UART_PORT_COUNT]; /**< 每口最近一次 IDLE 收到的字节数 */

/* ---------------------------- 内部工具 ---------------------------- */

static UART_HandleTypeDef *port_to_handle(BSP_UartPort_e port)
{
    switch (port)
    {
        case BSP_UART_1: return &huart1;
        case BSP_UART_2: return &huart2;
        case BSP_UART_3: return &huart3;
        case BSP_UART_6: return &huart6;
        default:         return NULL;
    }
}

static int handle_to_port(UART_HandleTypeDef *h)
{
    if (h == &huart1) { return BSP_UART_1; }
    if (h == &huart2) { return BSP_UART_2; }
    if (h == &huart3) { return BSP_UART_3; }
    if (h == &huart6) { return BSP_UART_6; }
    return -1;
}

static uint8_t port_is_ready(BSP_UartPort_e port)
{
    return (uint8_t)((port < BSP_UART_PORT_COUNT) && (s_port[port].ready != 0U));
}

/** 把字节推进环形缓冲（中断上下文）。环满时丢新字节，累加 dropped。 */
static void ring_push(BSP_UartPort_t *p, const uint8_t *src, uint16_t len)
{
    uint16_t head = p->head;
    uint16_t used = (uint16_t)((head - p->tail) & RING_MASK);
    uint16_t room = (uint16_t)(BSP_UART_RX_RING_SIZE - 1U - used);   /* 留 1 格区分空/满 */
    uint16_t first;

    if (len > room)
    {
        p->dropped += (uint32_t)(len - room);
        len = room;
    }
    if (len == 0U) { return; }

    first = (uint16_t)(BSP_UART_RX_RING_SIZE - head);
    if (first > len) { first = len; }

    memcpy(&p->ring[head], src, (size_t)first);
    if (len > first)
    {
        memcpy(&p->ring[0], &src[first], (size_t)(len - first));
    }

    p->head = (uint16_t)((head + len) & RING_MASK);
}

static void uart_start_rx(BSP_UartPort_e port)
{
    UART_HandleTypeDef *h = port_to_handle(port);
    BSP_UartPort_t *p = &s_port[port];
    p->retry = 0U;
    if (HAL_UARTEx_ReceiveToIdle_DMA(h, p->dma_buf, BSP_UART_RX_DMA_SIZE) != HAL_OK)
    {
        g_dbg_uart_restart_fail[port]++;
        p->retry = 1U;
        return;
    }
    /* Normal 模式下 HT 后还有 TC 或 IDLE，避免重复搬前半段。 */
    __HAL_DMA_DISABLE_IT(h->hdmarx, DMA_IT_HT);
}

void BSP_UART_RegisterRx(BSP_UartPort_e port)
{
    UART_HandleTypeDef *h = port_to_handle(port);
    if (!h || !h->hdmarx || h->hdmarx->Init.Mode != DMA_NORMAL || port_is_ready(port)) { return; }

    s_port[port].head     = 0U;
    s_port[port].tail     = 0U;
    s_port[port].dropped  = 0U;
    s_port[port].rx_total = 0U;
    s_port[port].ready    = 1U;
    uart_start_rx(port);
}

uint16_t BSP_UART_Read(BSP_UartPort_e port, uint8_t *dst, uint16_t cap)
{
    BSP_UartPort_t *p;
    uint16_t tail;
    uint16_t used;
    uint16_t n;
    uint16_t first;

    if ((dst == NULL) || (cap == 0U) || (!port_is_ready(port))) { return 0U; }
    p = &s_port[port];

    if (p->retry)
    {
        /* HAL 错误处理结束后在任务里恢复，不在中断里同步等待 DMA 停止。 */
        UART_HandleTypeDef *h = port_to_handle(port);
        if (HAL_UART_AbortReceive(h) == HAL_OK)
        {
            uart_start_rx(port);
        }
    }
    tail = p->tail;
    used = (uint16_t)((p->head - tail) & RING_MASK);
    if (used == 0U) { return 0U; }

    n = (used < cap) ? used : cap;

    first = (uint16_t)(BSP_UART_RX_RING_SIZE - tail);
    if (first > n) { first = n; }

    memcpy(dst, &p->ring[tail], (size_t)first);
    if (n > first)
    {
        memcpy(&dst[first], &p->ring[0], (size_t)(n - first));
    }

    p->tail = (uint16_t)((tail + n) & RING_MASK);

    g_dbg_uart_tail[port] = p->tail;
    return n;
}

uint8_t BSP_UART_Send(BSP_UartPort_e port, const uint8_t *data, uint16_t len)
{
    UART_HandleTypeDef *h = port_to_handle(port);

    if ((h == NULL) || (data == NULL) || (len == 0U) || (len > BSP_UART_TX_MAX)) { return 0U; }
    if (h->gState != HAL_UART_STATE_READY) { return 0U; }

    memcpy(s_port[port].txbuf, data, len);
    return (HAL_UART_Transmit_IT(h, s_port[port].txbuf, len) == HAL_OK) ? 1U : 0U;
}

uint32_t BSP_UART_GetDropped(BSP_UartPort_e port)
{
    return (port < BSP_UART_PORT_COUNT) ? s_port[port].dropped : 0U;
}

/* ---------------------------- IDLE 中断处理 ---------------------------- */

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *h, uint16_t size)
{
    int idx = handle_to_port(h);
    if (idx < 0 || !s_port[idx].ready || h->RxEventType == HAL_UART_RXEVENT_HT) { return; }
    BSP_UartPort_t *p = &s_port[idx];
    if (size <= BSP_UART_RX_DMA_SIZE)
    {
        ring_push(p, p->dma_buf, size);
        p->rx_total += size;
        g_dbg_uart_rxbytes[idx] = p->rx_total;
        g_dbg_uart_head[idx] = p->head;
        g_dbg_uart_dropped[idx] = p->dropped;
        g_dbg_uart_lastlen[idx] = size;
        if (h->RxEventType == HAL_UART_RXEVENT_IDLE) { g_dbg_uart_idle[idx]++; }
    }
    uart_start_rx((BSP_UartPort_e)idx);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *h)
{
    int idx = handle_to_port(h);
    if (idx < 0 || !s_port[idx].ready) { return; }
    g_dbg_uart_err[idx]++;
    s_port[idx].retry = 1U;
}
