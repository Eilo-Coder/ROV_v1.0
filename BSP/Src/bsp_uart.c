/**
  * @file    bsp_uart.c
  * @brief   串口通用传输层实现（接口说明见 bsp_uart.h）。
  * @details 数据流：
  *            接收：DMA -> 设备层缓冲 -> HAL_UARTEx_RxEventCallback（重启 DMA、记长度、置标志）
  *                  -> 任务层 BSP_UART_TakeFrame() 看到标志后交给设备层解析
  *            发送：BSP_UART_Send() 拷到内部缓冲 -> HAL_UART_Transmit_IT() 中断发完自动释放
  *
  *          两个 HAL 弱回调（RxEventCallback / ErrorCallback）全工程只有这一份强实现，
  *          其他任何地方都不要再写同名函数，否则链接报重复定义。
  */
#include "bsp_uart.h"
#include "usart.h"
#include <stddef.h>
#include <string.h>

/* ---------------------------- 内部状态 ---------------------------- */

typedef struct
{
    /* 接收 */
    uint8_t           *buf;                     /* 设备层注册的 DMA 接收缓冲 */
    uint16_t            cap;                    /* 缓冲容量                  */
    volatile uint16_t   len;                    /* 本帧实际收到的字节数      */
    volatile uint8_t    ready;                  /* 1 = 有一帧待设备层取走    */
    /* 发送 */
    uint8_t             txbuf[BSP_UART_TX_MAX]; /* 发送缓冲，发完前必须保持有效 */
} BSP_UartPort_t;

static BSP_UartPort_t s_port[BSP_UART_PORT_COUNT];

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

/** 某口是否已完成 DMA 接收注册。 */
static uint8_t port_is_ready(BSP_UartPort_e port)
{
    return (uint8_t)((port < BSP_UART_PORT_COUNT) && (s_port[port].buf != NULL));
}

/**
  * @brief  启动（或重启）一路 DMA 空闲中断接收。
  * @note   必须在"收到一帧"和"出错"之后都调一次：HAL 的 DMA 是单次模式，不重启就只收一帧。
  */
static void uart_start_rx(BSP_UartPort_e port)
{
    UART_HandleTypeDef *h = port_to_handle(port);
    if ((h == NULL) || (s_port[port].buf == NULL)) { return; }

    (void)HAL_UARTEx_ReceiveToIdle_DMA(h, s_port[port].buf, s_port[port].cap);

    /* 关"半满"中断：HAL 默认会在收到缓冲区一半时也触发回调，关掉后只在
     * IDLE（一帧发完）或收满时触发，保证每次回调对应一整帧。 */
    __HAL_DMA_DISABLE_IT(h->hdmarx, DMA_IT_HT);
}

/* ---------------------------- 对外接口 ---------------------------- */

void BSP_UART_RegisterRx(BSP_UartPort_e port, uint8_t *buf, uint16_t cap)
{
    if ((port >= BSP_UART_PORT_COUNT) || (buf == NULL) || (cap == 0U)) { return; }

    s_port[port].buf   = buf;
    s_port[port].cap   = cap;
    s_port[port].len   = 0U;
    s_port[port].ready = 0U;
    uart_start_rx(port);
}

uint8_t BSP_UART_TakeFrame(BSP_UartPort_e port, uint16_t *len)
{
    if ((len == NULL) || (!port_is_ready(port))) { return 0U; }

    /* 自愈：接收一旦停了（比如回调里重启 DMA 时 HAL 返回忙），这里把它拉起来，
     * 否则这路串口会"彻底哑掉"而且没有任何报错。 */
    if (port_to_handle(port)->RxState != HAL_UART_STATE_BUSY_RX)
    {
        uart_start_rx(port);
    }

    if (s_port[port].ready == 0U) { return 0U; }

    *len = s_port[port].len;
    s_port[port].ready = 0U;
    return 1U;
}

uint8_t BSP_UART_Send(BSP_UartPort_e port, const uint8_t *data, uint16_t len)
{
    UART_HandleTypeDef *h = port_to_handle(port);

    if ((h == NULL) || (data == NULL) || (len == 0U) || (len > BSP_UART_TX_MAX)) { return 0U; }
    if (h->gState != HAL_UART_STATE_READY) { return 0U; }   /* 上一帧还没发完 */

    memcpy(s_port[port].txbuf, data, len);                 /* 拷走，调用方缓冲可立即复用 */
    return (HAL_UART_Transmit_IT(h, s_port[port].txbuf, len) == HAL_OK) ? 1U : 0U;
}

/* ---------------------------- HAL 回调 ---------------------------- */

/**
  * @brief  一帧到达（IDLE 或收满）。只做三件事：重启 DMA、记长度、置标志。
  * @note   不在这里解析、不拷贝、不投队列——那些是设备层和任务层的事。
  */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    int idx = handle_to_port(huart);
    if ((idx < 0) || (s_port[idx].buf == NULL) || (Size > s_port[idx].cap)) { return; }

    uart_start_rx((BSP_UartPort_e)idx);   /* 先重启，再发布：防止发布后下一帧来了没人收 */
    s_port[idx].len   = Size;
    s_port[idx].ready = 1U;
}

/**
  * @brief  串口出错（溢出 ORE / 噪声 NE / 帧错误 FE 等）。
  * @note   这版 HAL 出错后只是把接收停掉，既不清错误标志、也不重启，
  *         不处理的话这路串口从此收不到数据，甚至中断风暴。所以这里：
  *         复位状态 -> 关 DMA 流 -> 清标志 -> 重新开始接收。
  */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    int idx = handle_to_port(huart);
    if ((idx < 0) || (s_port[idx].buf == NULL)) { return; }

    (void)HAL_UART_AbortReceive(huart);     /* 清 CR1/CR3 里的接收中断使能，RxState 置回 READY */
    (void)HAL_DMA_Abort(huart->hdmarx);     /* 兜底把 DMA 流关掉，否则下一步重启会返回 BUSY */
    __HAL_UART_CLEAR_OREFLAG(huart);        /* 读 SR 再读 DR，一次清掉 ORE/FE/NE/PE */
    uart_start_rx((BSP_UartPort_e)idx);
}
