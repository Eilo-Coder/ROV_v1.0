/**
  * @file    bsp_gpio.c
  * @brief   板级 GPIO 初始化与操作。
  */
#include "bsp_gpio.h"

void BSP_GPIO_Init(void)
{
    /* 片选默认"未选中"（高）。CubeMX 生成时初值为低，这里纠正为高，
       避免上电瞬间 SPI 从设备被同时选中。 */
    BMI088_ACCEL_CS_HIGH();
    BMI088_GYRO_CS_HIGH();
    W5500_CS_HIGH();
    HAL_GPIO_WritePin(BSP_FLASH_CS_PORT, BSP_FLASH_CS_PIN, GPIO_PIN_SET);

    /* W5500 复位释放；IST8310 复位释放 */
    W5500_RST_HIGH();
    IST8310_RST_HIGH();

    /* 灯全灭（低电平点亮，所以输出高） */
    BSP_LED_Set(0U, 0U, 0U);
    BSP_LED_Bat(0U);
}

void BSP_LED_Set(uint8_t r, uint8_t g, uint8_t b)
{
    HAL_GPIO_WritePin(BSP_LED_RED_PORT,   BSP_LED_RED_PIN,   r ? GPIO_PIN_RESET : GPIO_PIN_SET);
    HAL_GPIO_WritePin(BSP_LED_GREEN_PORT, BSP_LED_GREEN_PIN, g ? GPIO_PIN_RESET : GPIO_PIN_SET);
    HAL_GPIO_WritePin(BSP_LED_BLUE_PORT,  BSP_LED_BLUE_PIN,  b ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

void BSP_LED_Bat(uint8_t on)
{
    HAL_GPIO_WritePin(BSP_LED_BAT_PORT, BSP_LED_BAT_PIN, on ? GPIO_PIN_RESET : GPIO_PIN_SET);
}
