/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : Remote_Control.h
  * @brief          : SBUS 遥控器解析模块（USART3，100000 9N1）
  ******************************************************************************
  * @attention      : SBUS_Rx_Buf 是任务侧读缓冲，BSP_UART_Read() 把环形缓冲里的字节拷进来
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef DEVICE_REMOTE_CONTROL_H
#define DEVICE_REMOTE_CONTROL_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stdint.h"
#include "stdbool.h"

/* Defines ------------------------------------------------------------------*/

#define SBUS_RX_BUF_NUM  100u      /* 任务侧读缓冲大小：一次 BSP_UART_Read() 最多取这么多字节 */

/**
 * @brief 接收累积区大小。
 * @note  SBUS 是连续流，IDLE 不保证落在帧边界（可能收到半帧、也可能两帧粘一起），
 *        所以设备层自己留一块跨调用存活的累积区拼接，再按帧头帧尾扫出完整帧。
 *        100（单次读取上限）+ 24（不足一帧的尾巴）= 124，取 128 留足余量。
 */
#define SBUS_RX_ACC_NUM  128u

/* Exported types ------------------------------------------------------------*/

typedef enum
{
    UP      = 0x00U,  /* 拨杆居上                       */
    CENTER  = 0x01U,  /* 拨杆居中                    */
    DOWN    = 0x02U,  /* 拨杆居下     */

} SBUS_Channel_State;

/**
 * @brief 拨杆状态变化回调类型
 * @param state: 新的拨杆状态
 * @note  边沿触发：仅在通道状态发生变化时调用一次
 *        回调与通道一一对应（注册时已指定通道），无需再传通道号
 */
typedef void (*SBUS_ChannelCallback)(SBUS_Channel_State state);


/**
 * @brief SBUS 通道数据结构体（16 通道 + 连接状态）
 * @note  SBUS 协议：25 字节帧，22 字节承载 16 通道，每通道 11 bit（0~2047）
 *        CH[16] 与 CH1~CH16 通过 union 共用同一块内存：
 *        既支持按名访问（CH1），也支持按索引循环访问（CH[i]）
 */
typedef struct
{
    union
    {
        uint16_t CH[16];              /* 数组形式访问，供状态机循环使用 */
        struct
        {
            uint16_t CH1;             /* 通道 1 数值（0~2047）                         */
            uint16_t CH2;             /* 通道 2 数值（0~2047）                         */
            uint16_t CH3;             /* 通道 3 数值（0~2047）                         */
            uint16_t CH4;             /* 通道 4 数值（0~2047）                         */
            uint16_t CH5;             /* 通道 5 数值（0~2047）                         */
            uint16_t CH6;             /* 通道 6 数值（0~2047）                         */
            uint16_t CH7;             /* 通道 7 数值（0~2047）                         */
            uint16_t CH8;             /* 通道 8 数值（0~2047）                         */
            uint16_t CH9;             /* 通道 9 数值（0~2047）                         */
            uint16_t CH10;            /* 通道 10 数值（0~2047）                        */
            uint16_t CH11;            /* 通道 11 数值（0~2047）                        */
            uint16_t CH12;            /* 通道 12 数值（0~2047）                        */
            uint16_t CH13;            /* 通道 13 数值（0~2047）                        */
            uint16_t CH14;            /* 通道 14 数值（0~2047）                        */
            uint16_t CH15;            /* 通道 15 数值（0~2047）                        */
            uint16_t CH16;            /* 通道 16 数值（0~2047）                        */
        };
    };
    uint8_t  ConnectState;            /* 连接状态：0 = 未连接，1 = 正常连接            */
    uint8_t  FrameLost;               /* 帧丢失标志：0 = 正常，1 = 丢帧                */
    uint8_t  Failsafe;                /* 失控保护标志：0 = 正常，1 = 失控保护激活       */
    SBUS_Channel_State State[16];     /* 各通道当前拨杆状态（设备层跟踪，应用层可读） */
} Remote_Control_Typedef;

/* Exported variables --------------------------------------------------------*/

extern uint8_t SBUS_Rx_Buf[SBUS_RX_BUF_NUM];
extern Remote_Control_Typedef remote_control;

/* Exported functions prototypes ---------------------------------------------*/

/**
 * @brief  启动 USART3 的 DMA + IDLE 接收（环形缓冲由 BSP 内部持有）。
 * @note   在调度器启动前调用一次（App_Init）。开机默认"未连接"，收到第一帧合法数据才算连上。
 */
void Remote_UART_Init(void);

/**
 * @brief  SBUS 接收处理：从 BSP 环形缓冲取字节、拼接、按帧头帧尾扫帧，合法则解析到
 *        remote_control；同时按调用次数做失联超时判定。
 * @retval true = 本次收到了一帧合法数据；false = 无新帧 / 帧不合法 / 失控保护中
 * @note   必须由 RemoteTaskFunction 每 10ms 周期调用，失联判定靠调用次数计
 */
bool Remote_Data_Check(void);

/**
 * @brief  将 25 字节 SBUS 原始帧解成 16 通道数值（不做帧校验、不改 ConnectState）
 * @param  sbus_buf: SBUS 25 字节原始帧指针
 * @param  remote_ctrl: 通道数据输出结构体
 * @note   校验在 Remote_Data_Check 里做；连接状态由 Remote_Data_Check 的超时逻辑统一维护
 */
void SBUS_TO_RC(const uint8_t *sbus_buf, Remote_Control_Typedef *remote_ctrl);

/**
 * @brief  根据通道值判断各通道拨杆三态（上/中/下），状态变化时触发回调
 * @param  remote_ctrl: 遥控器数据结构体指针
 * @retval 无
 * @note   阈值：<500 居下；800~1300 居中；>1800 居上；其余为死区（保持上一状态）
 */
void SBUS_Channel_State_Update(Remote_Control_Typedef *remote_ctrl);

/**
 * @brief  注册某通道拨杆状态变化回调（应用层调用）
 * @param  channel: 通道索引（0~15，对应 CH1~CH16）
 * @param  callback: 状态变化回调（可为 NULL 取消注册）
 * @retval true: 注册成功 / false: 通道号越界
 */
bool SBUS_Channel_Register(uint8_t channel, SBUS_ChannelCallback callback);

#ifdef __cplusplus
}
#endif

#endif /* DEVICE_REMOTE_CONTROL_H */
