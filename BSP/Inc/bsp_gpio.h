/**
  * @file    bsp_gpio.h
  * @brief   板级 GPIO 映射与操作：片选、复位、状态灯。
  * @note    所有物理引脚集中定义在本文件，换机型只改这里，不要改 CubeMX 生成文件。
  *          引脚与 CubeMX Pinout 必须一致（已按 ROV_v1.0.ioc 核对）。
  */
#ifndef BSP_GPIO_H
#define BSP_GPIO_H

#include "main.h"

/* ---------------- 片选 / 复位（低有效） ---------------- */
#define BSP_BMI_ACCEL_CS_PORT     GPIOC
#define BSP_BMI_ACCEL_CS_PIN      GPIO_PIN_14

#define BSP_BMI_GYRO_CS_PORT      GPIOC
#define BSP_BMI_GYRO_CS_PIN       GPIO_PIN_15

#define BSP_W5500_CS_PORT         GPIOB
#define BSP_W5500_CS_PIN          GPIO_PIN_12

#define BSP_W5500_RST_PORT        GPIOE
#define BSP_W5500_RST_PIN         GPIO_PIN_8

#define BSP_IST8310_RST_PORT      GPIOE
#define BSP_IST8310_RST_PIN       GPIO_PIN_1

#define BSP_IST8310_DRDY_PORT     GPIOE
#define BSP_IST8310_DRDY_PIN      GPIO_PIN_0

#define BSP_FLASH_CS_PORT         GPIOD
#define BSP_FLASH_CS_PIN          GPIO_PIN_2

/* ---------------- 状态灯（低电平点亮） ---------------- */
#define BSP_LED_RED_PORT          GPIOE
#define BSP_LED_RED_PIN           GPIO_PIN_4
#define BSP_LED_GREEN_PORT        GPIOE
#define BSP_LED_GREEN_PIN         GPIO_PIN_3
#define BSP_LED_BLUE_PORT         GPIOE
#define BSP_LED_BLUE_PIN          GPIO_PIN_2
#define BSP_LED_BAT_PORT          GPIOD
#define BSP_LED_BAT_PIN           GPIO_PIN_11

/* ---------------- 片选快捷宏 ---------------- */
#define BMI088_ACCEL_CS_LOW()   HAL_GPIO_WritePin(BSP_BMI_ACCEL_CS_PORT, BSP_BMI_ACCEL_CS_PIN, GPIO_PIN_RESET)
#define BMI088_ACCEL_CS_HIGH()  HAL_GPIO_WritePin(BSP_BMI_ACCEL_CS_PORT, BSP_BMI_ACCEL_CS_PIN, GPIO_PIN_SET)
#define BMI088_GYRO_CS_LOW()    HAL_GPIO_WritePin(BSP_BMI_GYRO_CS_PORT,  BSP_BMI_GYRO_CS_PIN,  GPIO_PIN_RESET)
#define BMI088_GYRO_CS_HIGH()   HAL_GPIO_WritePin(BSP_BMI_GYRO_CS_PORT,  BSP_BMI_GYRO_CS_PIN,  GPIO_PIN_SET)

#define W5500_CS_LOW()          HAL_GPIO_WritePin(BSP_W5500_CS_PORT, BSP_W5500_CS_PIN, GPIO_PIN_RESET)
#define W5500_CS_HIGH()         HAL_GPIO_WritePin(BSP_W5500_CS_PORT, BSP_W5500_CS_PIN, GPIO_PIN_SET)
#define W5500_RST_LOW()         HAL_GPIO_WritePin(BSP_W5500_RST_PORT, BSP_W5500_RST_PIN, GPIO_PIN_RESET)
#define W5500_RST_HIGH()        HAL_GPIO_WritePin(BSP_W5500_RST_PORT, BSP_W5500_RST_PIN, GPIO_PIN_SET)

#define IST8310_RST_LOW()       HAL_GPIO_WritePin(BSP_IST8310_RST_PORT, BSP_IST8310_RST_PIN, GPIO_PIN_RESET)
#define IST8310_RST_HIGH()      HAL_GPIO_WritePin(BSP_IST8310_RST_PORT, BSP_IST8310_RST_PIN, GPIO_PIN_SET)

/** 初始化片选/复位默认电平，并把片选置为"未选中"。 */
void BSP_GPIO_Init(void);

/** 三色灯控制，参数非 0 表示点亮。 */
void BSP_LED_Set(uint8_t r, uint8_t g, uint8_t b);

/** 电池指示灯。 */
void BSP_LED_Bat(uint8_t on);

#endif /* BSP_GPIO_H */
