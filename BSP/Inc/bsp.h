/**
  * @file    bsp.h
  * @brief   BSP 层统一入口：按依赖顺序初始化全部板级外设。
  * @note    调用时机：main.c 中 osKernelStart() 之前（HAL 外设已由 CubeMX 初始化）。
  *          依赖方向：Application → Components → BSP → HAL，禁止反向 include。
  */
#ifndef BSP_H
#define BSP_H

#include "bsp_gpio.h"
#include "bsp_adc.h"
#include "bsp_pwm.h"
#include "bsp_spi.h"
#include "bsp_uart.h"
#include "bsp_can.h"

/** 初始化 GPIO（片选/复位/灯）、SPI、PWM、UART、ADC、CAN。 */
void BSP_Init(void);

#endif /* BSP_H */
