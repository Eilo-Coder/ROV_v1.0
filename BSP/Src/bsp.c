/**
  * @file    bsp.c
  * @brief   BSP 层统一初始化实现。
  */
#include "bsp.h"
#include "bsp_dwt.h"
#include "bsp_soft_i2c.h"
#include "main.h"

void BSP_Init(void)
{
    /* DWT 周期计数器必须最先使能：BMI088 的初始化时序依赖微秒级延时
       （SPI 复位后要等 80 ms、写寄存器之间要等 150 us），DWT 没使能的话
       DWT_Delay_* 会因为 CYCCNT 恒为 0 而立刻返回，传感器时序就全乱了。
       CPU 频率取 SystemCoreClock（CubeMX 配的是 168 MHz）。 */
    BSP_DWT_Init(SystemCoreClock / 1000000U);

    /* 先定住引脚电平，再开外设，避免上电毛刺 */
    BSP_GPIO_Init();

    BSP_SPI_Init();
    BSP_PWM_Init();
    /* 串口接收由设备层注册后启动（Remote_UART_Init / MiniPC_UART_Init），见 App_Init */
    BSP_ADC_Init();
    BSP_CAN_Init();

    /* 软件 I2C 总线：拉回空闲态 + 9 时钟恢复（上电时从机可能还拽着 SDA）。
       引脚方向已由 CubeMX 的 gpio.c 配好，这里只管电平与总线恢复。 */
    BSP_SI2C_Init();
}
