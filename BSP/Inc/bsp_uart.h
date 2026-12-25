/* DMA Normal + HAL ReceiveToIdle，环形缓冲由单一任务读取。 */
#ifndef BSP_UART_H
#define BSP_UART_H

#include <stdint.h>


#define BSP_UART_TX_MAX        64U    /**< 中断发送缓冲上限，单帧超过此长度会被拒绝 */

#define BSP_UART_RX_DMA_SIZE   128U   /**< DMA 落地缓冲大小（每口），一帧放不下时可多次回调 */

/**
  * @brief 接收环形缓冲大小（每口），**必须是 2 的幂**。
  * @note  容量决定"任务两次轮询之间最多能缓存多少字节"。
  *        环满时丢弃新字节并累加 BSP_UART_GetDropped()，不会破坏已有数据。
  */
#define BSP_UART_RX_RING_SIZE  512U

typedef enum
{
    BSP_UART_1 = 0,
    BSP_UART_2,
    BSP_UART_3,
    BSP_UART_6,
    BSP_UART_PORT_COUNT
} BSP_UartPort_e;

/**
  * @brief  启动某路串口的 DMA + IDLE 接收（环形缓冲由 BSP 内部持有）。
  * @param  port 端口
  * @note   之后每收到一帧（IDLE 或 DMA 满），ISR 会自动把字节搬进环形缓冲并重启 DMA，
  *         不需要设备层再管。调度器启动前调用一次。
  */
void BSP_UART_RegisterRx(BSP_UartPort_e port);

/**
  * @brief  从环形缓冲取出字节（非阻塞），拷到调用方缓冲。
  * @param  port 端口
  * @param  dst  目标缓冲（调用方持有，函数返回后即可解析）
  * @param  cap  dst 的容量
  * @return 实际取出的字节数；0 = 没有新数据 / 参数非法 / 该口未注册
  * @note   调用后已取出的字节从环形缓冲移除。返回的长度**不保证是整帧**：
  *         可能不足一帧（断帧）、也可能是多帧粘在一起，拼接与扫帧由设备层负责。
  *         本函数顺带做"自愈"：接收若因任何原因停了会在这里重启，
  *         所以任务要周期性地调它，不要只在想收数据时才调。
  */
uint16_t BSP_UART_Read(BSP_UartPort_e port, uint8_t *dst, uint16_t cap);

/**
  * @brief  非阻塞发送一帧（中断方式）。
  * @param  port 端口
  * @param  data 数据首地址（内部会拷贝，调用完即可释放）
  * @param  len  字节数，<= BSP_UART_TX_MAX
  * @return 1 = 已交给硬件发送；0 = 参数非法 / 上一帧还在发 / 启动失败
  */
uint8_t BSP_UART_Send(BSP_UartPort_e port, const uint8_t *data, uint16_t len);

/**
  * @brief  读某口环形缓冲溢出丢弃的累计字节数（诊断用）。
  * @note   正常应为 0。持续增长说明任务轮询太慢或对端发得太快，
  *         需要加大 BSP_UART_RX_RING_SIZE 或缩短任务周期。
  */
uint32_t BSP_UART_GetDropped(BSP_UartPort_e port);

/* ---------- 调试镜像（全局，watch 用，不参与业务逻辑） ---------- */

/**
 * @brief 每口接收状态的全局镜像，按端口下标访问。
 *        端口下标：BSP_UART_1 = 0，BSP_UART_2 = 1，BSP_UART_3 = 2，**BSP_UART_6 = 3**。
 *
 *        上位机（USART6）没数据时的排查顺序：
 *          g_dbg_uart_idle[3]    不涨 -> 物理层：TX/RX 接反、没共地、波特率不是 115200
 *          g_dbg_uart_err[3]     在涨 -> 帧错误/溢出，多半是波特率或电平不对
 *          g_dbg_uart_rxbytes[3] 涨得很慢 -> 上位机发帧周期太长
 *          head 在涨、tail 不动 -> HostTask 没在跑（任务被饿死或没创建）
 *          g_dbg_uart_dropped[3] > 0 -> 环形缓冲溢出，任务轮询太慢
 *          g_dbg_uart_lastlen[3]     -> 最近一次 IDLE 收到的字节数（0xC1 帧应约 17）
 */
extern uint32_t g_dbg_uart_idle[BSP_UART_PORT_COUNT];    /**< IDLE 回调累计次数 */
extern uint32_t g_dbg_uart_err[BSP_UART_PORT_COUNT];     /**< 串口错误回调累计次数（正常恒为 0） */
extern uint32_t g_dbg_uart_rxbytes[BSP_UART_PORT_COUNT]; /**< 累计收到的字节数 */
extern uint16_t g_dbg_uart_head[BSP_UART_PORT_COUNT];    /**< 环形缓冲写指针 */
extern uint16_t g_dbg_uart_tail[BSP_UART_PORT_COUNT];    /**< 环形缓冲读指针 */
extern uint32_t g_dbg_uart_dropped[BSP_UART_PORT_COUNT]; /**< 环满丢弃的累计字节数 */
extern uint16_t g_dbg_uart_lastlen[BSP_UART_PORT_COUNT]; /**< 最近一次 IDLE 收到的字节数 */

extern volatile uint32_t g_dbg_uart_restart_fail[BSP_UART_PORT_COUNT];

#endif /* BSP_UART_H */
