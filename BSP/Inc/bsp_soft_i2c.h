/**
  ******************************************************************************
  * @file    bsp_soft_i2c.h
  * @brief   通用软件 I2C 总线层（位翻转 + 帧级事务），任何 I2C 器件都能复用。
  * @details BSP 只做"搬字节 + 时序"，不认识任何寄存器含义、不碰 RTOS，
  *          所以换工程时整个文件可以直接搬走（只依赖 HAL_GPIO 和 DWT_Delay_us）。
  *
  *          【新接一个 I2C 设备只要两步】
  *            1) 在 BSP_SI2C_Bus_e 里加一项（例如 BSP_SI2C_2）
  *            2) 在 bsp_soft_i2c.c 的 s_bus_cfg[] 里加一行引脚 + 时序
  *          设备层代码不用动，直接 BSP_SI2C_ReadRegs(BSP_SI2C_2, addr7, ...) 即可。
  *          同一个总线上挂多个器件更简单：共用一个 bus 号，地址不同就行。
  *
  *          【地址约定】全部用 **7 位地址**（如 MS5837 = 0x76、IST8310 = 0x0C），
  *          读写方向位由本层内部拼，不用自己左移。
  *
  *          【为什么是忙等】软件 I2C 的 SCL 半周期是微秒级，RTOS 的 osDelay 最小
  *          粒度是 1 ms tick，表达不了 2 μs，所以位级时序只能忙等（靠 DWT 计数器，
  *          不受编译优化影响）。长耗时等待（如 ADC 转换）请设备层用 osDelay 让出 CPU。
  *
  *          【并发】同一路总线不要被两个任务同时访问（BSP 层不加锁），
  *          不同总线之间互不影响。
  ******************************************************************************
  */
#ifndef BSP_SOFT_I2C_H
#define BSP_SOFT_I2C_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

/* Exported types ------------------------------------------------------------*/

/**
  * @brief  软件 I2C 总线编号。新增总线在此追加，并在 bsp_soft_i2c.c 补配置行。
  */
typedef enum
{
    BSP_SI2C_1 = 0,   /**< PB10=SCL / PB11=SDA（MS5837 压力传感器） */
    BSP_SI2C_BUS_COUNT
} BSP_SI2C_Bus_e;

/* Exported functions --------------------------------------------------------*/

/**
  * @brief  总线初始化：把 SCL/SDA 拉高到空闲态，并做一次 9 时钟总线恢复。
  * @note   引脚方向（开漏/推挽）由 CubeMX 的 gpio.c 配置，本函数不改。
  *         上电或从机卡死总线后调用一次即可；BSP_Init 里已自动调用。
  */
void BSP_SI2C_Init(void);

/**
  * @brief  手动做一次总线恢复（发 9 个 SCL 时钟 + STOP，把被从机拉死的 SDA 放开）。
  * @param  bus 总线编号
  * @note   某次事务失败后可调用，再重试。
  */
void BSP_SI2C_BusRecover(BSP_SI2C_Bus_e bus);

/**
  * @brief  探测总线上某个地址是否有器件应答。
  * @param  bus   总线编号
  * @param  addr7 7 位从机地址
  * @retval true = 收到 ACK（器件在线）
  */
bool BSP_SI2C_Probe(BSP_SI2C_Bus_e bus, uint8_t addr7);

/**
  * @brief  写事务：START -> 地址(W) -> data[0..len-1] -> STOP。
  * @param  bus   总线编号
  * @param  addr7 7 位从机地址
  * @param  data  待发送数据
  * @param  len   字节数（0 = 只发地址，用于纯探测）
  * @retval true = 全程 ACK 正常；false = 任一字节无 ACK（已自动发 STOP 释放总线）
  */
bool BSP_SI2C_SendBytes(BSP_SI2C_Bus_e bus, uint8_t addr7,
                        const uint8_t *data, uint16_t len);

/**
  * @brief  读事务：START -> 地址(R) -> 连续读 len 字节（最后一字节回 NACK）-> STOP。
  * @param  bus   总线编号
  * @param  addr7 7 位从机地址
  * @param  buf   接收缓冲
  * @param  len   字节数（必须 >= 1）
  * @retval true = 地址有 ACK 且读满 len 字节；false = 地址无 ACK（已自动发 STOP）
  */
bool BSP_SI2C_ReceiveBytes(BSP_SI2C_Bus_e bus, uint8_t addr7,
                           uint8_t *buf, uint16_t len);

/**
  * @brief  写寄存器事务：START -> 地址(W) -> cmd -> data[0..len-1] -> STOP。
  * @param  bus   总线编号
  * @param  addr7 7 位从机地址
  * @param  cmd   寄存器地址 / 命令字节
  * @param  data  附加数据，可为 NULL（此时 len 必须为 0）
  * @param  len   附加数据字节数
  * @retval true = 全部 ACK 正常
  * @note   大多数"寄存器型"器件（磁力计、EEPROM、OLED）都用这个。
  */
bool BSP_SI2C_WriteRegs(BSP_SI2C_Bus_e bus, uint8_t addr7, uint8_t cmd,
                        const uint8_t *data, uint16_t len);

/**
  * @brief  读寄存器事务：START -> 地址(W) -> cmd -> STOP -> START -> 地址(R) -> 读 len 字节 -> STOP。
  * @param  bus   总线编号
  * @param  addr7 7 位从机地址
  * @param  cmd   寄存器地址 / 命令字节
  * @param  buf   接收缓冲
  * @param  len   字节数（必须 >= 1）
  * @retval true = 全程 ACK 正常且读满 len 字节
  * @note   MS5837 读 PROM / 读 ADC 就是这个形状（写命令后必须重新起始才能读）。
  */
bool BSP_SI2C_ReadRegs(BSP_SI2C_Bus_e bus, uint8_t addr7, uint8_t cmd,
                       uint8_t *buf, uint16_t len);

/* ---------- 低层逃生口：时序特殊的器件可以自己拼事务 ---------- */

/** @brief 发送起始信号（调用方负责后续事务与 STOP） */
void BSP_SI2C_Start(BSP_SI2C_Bus_e bus);
/** @brief 发送停止信号，释放总线 */
void BSP_SI2C_Stop(BSP_SI2C_Bus_e bus);
/** @brief 发送一个字节并等待 ACK；@retval true = 收到 ACK */
bool BSP_SI2C_SendByte(BSP_SI2C_Bus_e bus, uint8_t data);
/** @brief 读一个字节；@param ack true=回 ACK（继续读），false=回 NACK（本次读完） */
uint8_t BSP_SI2C_ReadByte(BSP_SI2C_Bus_e bus, bool ack);

#ifdef __cplusplus
}
#endif

#endif /* BSP_SOFT_I2C_H */
