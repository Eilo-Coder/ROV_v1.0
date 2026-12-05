/**
  * @file    app_init.c
  * @brief   应用层统一初始化：按 BSP → Device → 全局状态 的顺序。
  * @note    任务函数体内的初始化（如 IMU 校准）不放这里，避免拖慢启动。
  */
#include "app_init.h"
#include "app_rov.h"
#include "bsp.h"
#include "Remote_Control.h"
#include "MiniPC.h"

void App_Init(void)
{
    /* 1. 板级外设（DMA/时基/GPIO 已由 CubeMX 初始化，这里只做 BSP 层补充） */
    BSP_Init();

    /* 2. 设备驱动：把各自的 DMA 接收缓冲注册到 BSP 并启动 IDLE 接收 */
    Remote_UART_Init();   /* USART3  SBUS 遥控   */
    MiniPC_UART_Init();   /* USART6  鲁班猫      */

    /* 3. 全局运行状态与互斥 */
    App_RovInit();
}
