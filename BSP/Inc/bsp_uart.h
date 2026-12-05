/**
  * @file    bsp_uart.h
  * @brief   串口通用传输层：DMA + IDLE 整帧接收（非阻塞）、中断发送（非阻塞）。
  * @details BSP 只做"搬字节"，不认识队列、不解析任何协议，所以任何串口设备都能复用：
  *
  *          接收：设备层定义缓冲 Xxx_Rx_Buf，调 BSP_UART_RegisterRx(port,buf,cap)
  *                DMA 直接往该缓冲写；每收到一帧（IDLE）回调里自动重启 DMA
  *                任务周期调 BSP_UART_TakeFrame(port,&len) 得到"有没有新帧 + 长度"
  *          发送：BSP_UART_Send(port,data,len) 把数据拷进 BSP 内部缓冲后中断发送
  *                上一帧还没发完就返回 0（忙），不会阻塞任务
  *
  *          新接一路串口设备只要三步（USART3 SBUS / USART6 MiniPC 就是这么写的）：
  *            1) 设备层：Xxx_UART_Init()  -> BSP_UART_RegisterRx()
  *            2) 设备层：Xxx_Data_Check() -> BSP_UART_TakeFrame() + 判断 + 解析
  *            3) 任务层：循环里 if (Xxx_Data_Check()) { 投队列 }
  *
  *          端口映射（与 .ioc 一致）：
  *          USART1 PB6/PB7   USART2 PD5/PD6（未配 DMA，不能注册）
  *          USART3 PD8/PD9（SBUS 遥控）   USART6 PC6/PC7（鲁班猫 MiniPC）
  */
#ifndef BSP_UART_H
#define BSP_UART_H

#include <stdint.h>

#define BSP_UART_TX_MAX   64U   /**< 中断发送缓冲上限，单帧超过此长度会被拒绝 */

typedef enum
{
    BSP_UART_1 = 0,
    BSP_UART_2,
    BSP_UART_3,
    BSP_UART_6,
    BSP_UART_PORT_COUNT
} BSP_UartPort_e;

/**
  * @brief  把设备层的接收缓冲挂到某路串口，并启动 DMA 空闲中断接收。
  * @param  port 端口
  * @param  buf  接收缓冲（必须在普通 SRAM，不能放 CCM，DMA 够不着）
  * @param  cap  缓冲容量（建议 >= 2 倍帧长）
  * @note   之后每收到一帧，DMA 都会自动重新挂回这个缓冲，不需要再调。
  */
void BSP_UART_RegisterRx(BSP_UartPort_e port, uint8_t *buf, uint16_t cap);

/**
  * @brief  查询并取走"新帧到达"标志（非阻塞），数据本身仍在设备层的缓冲里。
  * @param  port 端口
  * @param  len  返回本帧实际字节数
  * @return 1 = 有一帧新数据；0 = 没有新帧
  * @note   调用后标志自动清零。本函数顺带做"自愈"：接收若因任何原因停了会在这里重启，
  *         所以任务要周期性地调它，不要只在想收数据时才调。
  */
uint8_t BSP_UART_TakeFrame(BSP_UartPort_e port, uint16_t *len);

/**
  * @brief  非阻塞发送一帧（中断方式）。
  * @param  port 端口
  * @param  data 数据首地址（内部会拷贝，调用完即可释放）
  * @param  len  字节数，<= BSP_UART_TX_MAX
  * @return 1 = 已交给硬件发送；0 = 参数非法 / 上一帧还在发 / 启动失败
  */
uint8_t BSP_UART_Send(BSP_UartPort_e port, const uint8_t *data, uint16_t len);

#endif /* BSP_UART_H */
