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
#define BSP_BMI_ACCEL_CS_PORT     GPIOC  /**< BMI088 加速度计片选端口 */
#define BSP_BMI_ACCEL_CS_PIN      GPIO_PIN_14  /**< BMI088 加速度计片选引脚 */

#define BSP_BMI_GYRO_CS_PORT      GPIOC  /**< BMI088 陀螺仪片选端口 */
#define BSP_BMI_GYRO_CS_PIN       GPIO_PIN_15  /**< BMI088 陀螺仪片选引脚 */

#define BSP_W5500_CS_PORT         GPIOB  /**< W5500 片选端口 */
#define BSP_W5500_CS_PIN          GPIO_PIN_12  /**< W5500 片选引脚 */

#define BSP_W5500_RST_PORT        GPIOE  /**< W5500 复位端口 */
#define BSP_W5500_RST_PIN         GPIO_PIN_8  /**< W5500 复位引脚 */

#define BSP_IST8310_RST_PORT      GPIOE  /**< IST8310 复位端口 */
#define BSP_IST8310_RST_PIN       GPIO_PIN_1  /**< IST8310 复位引脚 */

#define BSP_IST8310_DRDY_PORT     GPIOE  /**< IST8310 数据就绪端口 */
#define BSP_IST8310_DRDY_PIN      GPIO_PIN_0  /**< IST8310 数据就绪引脚 */

#define BSP_FLASH_CS_PORT         GPIOD  /**< Flash 片选端口 */
#define BSP_FLASH_CS_PIN          GPIO_PIN_2  /**< Flash 片选引脚 */

/* ---------------- 状态灯（低电平点亮） ---------------- */
#define BSP_LED_RED_PORT          GPIOE  /**< 红灯端口 */
#define BSP_LED_RED_PIN           GPIO_PIN_4  /**< 红灯引脚 */
#define BSP_LED_GREEN_PORT        GPIOE  /**< 绿灯端口 */
#define BSP_LED_GREEN_PIN         GPIO_PIN_3  /**< 绿灯引脚 */
#define BSP_LED_BLUE_PORT         GPIOE  /**< 蓝灯端口 */
#define BSP_LED_BLUE_PIN          GPIO_PIN_2  /**< 蓝灯引脚 */
#define BSP_LED_BAT_PORT          GPIOD  /**< 电池灯端口 */
#define BSP_LED_BAT_PIN           GPIO_PIN_11  /**< 电池灯引脚 */

/* ---------------- 片选快捷宏 ---------------- */
#define BMI088_ACCEL_CS_LOW()   HAL_GPIO_WritePin(BSP_BMI_ACCEL_CS_PORT, BSP_BMI_ACCEL_CS_PIN, GPIO_PIN_RESET)  /**< 拉低加速度计片选（选中器件） */
#define BMI088_ACCEL_CS_HIGH()  HAL_GPIO_WritePin(BSP_BMI_ACCEL_CS_PORT, BSP_BMI_ACCEL_CS_PIN, GPIO_PIN_SET)  /**< 拉高加速度计片选（释放器件） */
#define BMI088_GYRO_CS_LOW()    HAL_GPIO_WritePin(BSP_BMI_GYRO_CS_PORT,  BSP_BMI_GYRO_CS_PIN,  GPIO_PIN_RESET)  /**< 拉低陀螺仪片选（选中器件） */
#define BMI088_GYRO_CS_HIGH()   HAL_GPIO_WritePin(BSP_BMI_GYRO_CS_PORT,  BSP_BMI_GYRO_CS_PIN,  GPIO_PIN_SET)  /**< 拉高陀螺仪片选（释放器件） */

#define W5500_CS_LOW()          HAL_GPIO_WritePin(BSP_W5500_CS_PORT, BSP_W5500_CS_PIN, GPIO_PIN_RESET)  /**< 拉低 W5500 片选（选中器件） */
#define W5500_CS_HIGH()         HAL_GPIO_WritePin(BSP_W5500_CS_PORT, BSP_W5500_CS_PIN, GPIO_PIN_SET)  /**< 拉高 W5500 片选（释放器件） */
#define W5500_RST_LOW()         HAL_GPIO_WritePin(BSP_W5500_RST_PORT, BSP_W5500_RST_PIN, GPIO_PIN_RESET)  /**< 拉低 W5500 复位脚 */
#define W5500_RST_HIGH()        HAL_GPIO_WritePin(BSP_W5500_RST_PORT, BSP_W5500_RST_PIN, GPIO_PIN_SET)  /**< 拉高 W5500 复位脚 */

#define IST8310_RST_LOW()       HAL_GPIO_WritePin(BSP_IST8310_RST_PORT, BSP_IST8310_RST_PIN, GPIO_PIN_RESET)  /**< 拉低 IST8310 复位脚 */
#define IST8310_RST_HIGH()      HAL_GPIO_WritePin(BSP_IST8310_RST_PORT, BSP_IST8310_RST_PIN, GPIO_PIN_SET)  /**< 拉高 IST8310 复位脚 */

/** 初始化片选/复位默认电平，并把片选置为"未选中"。 */
void BSP_GPIO_Init(void);

/** 三色灯控制，参数非 0 表示点亮。 */
void BSP_LED_Set(uint8_t r, uint8_t g, uint8_t b);

/** 电池指示灯。 */
void BSP_LED_Bat(uint8_t on);

#endif /* BSP_GPIO_H */
