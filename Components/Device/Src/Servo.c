/**
  ******************************************************************************
  * @file    Servo.c
  * @brief   六路舵机命令映射实现（限幅 → 一阶低通 → 零位偏移 → PWM）
  ******************************************************************************
  */

#include "Servo.h"
#include "bsp_pwm.h"
#include <stddef.h>

/* 每路滤波状态（单位：命令值，±1000），模块私有单一写入者 */
static float s_last[6];

void Servo_Init(void)
{
    uint8_t i;

    /* 滤波基线 = 0（对应中位），首帧不会从某个随机值慢慢爬过来 */
    for (i = 0U; i < 6U; i++)
    {
        s_last[i] = 0.0f;
        BSP_PWM_SetServo(i, BSP_SERVO_MID_US);
    }
}

void Servo_Update(const int16_t cmd[6])
{
    uint8_t i;

    if (cmd == NULL) { return; }

    for (i = 0U; i < 6U; i++)
    {
        int32_t v = (int32_t)cmd[i];
        int32_t us;

        /* 1) 限幅 ±1000（用 int32 避免边界处溢出） */
        if (v >  SERVO_CMD_LIMIT) { v =  SERVO_CMD_LIMIT; }
        if (v < -SERVO_CMD_LIMIT) { v = -SERVO_CMD_LIMIT; }

        /* 2) 一阶低通：last = alpha*new + (1-alpha)*last
           （与旧工程 filter(0.1f, ...) 完全一致；浮点状态模块私有） */
        s_last[i] = SERVO_LPF_ALPHA * (float)v + (1.0f - SERVO_LPF_ALPHA) * s_last[i];

        /* 3) 零位 + 偏移 → 脉宽；BSP_PWM_SetServo 内部再钳到 500~2500us */
        us = (int32_t)BSP_SERVO_MID_US + (int32_t)s_last[i];
        BSP_PWM_SetServo(i, (uint16_t)us);
    }
}
