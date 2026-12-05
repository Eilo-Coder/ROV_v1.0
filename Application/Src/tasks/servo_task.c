/**
  * @file    servo_task.c
  * @brief   6 路舵机 PWM 输出
  * @note    入口函数 Servo_Task 由 CubeMX 在 MX_FREERTOS_Init() 中以 osThreadNew 创建，
  *          函数名必须与 .ioc 的 Entry Function 逐字一致（As external 约定）。
  *          队列由 CubeMX 统一创建，本任务只使用句柄，严禁再次 osMessageQueueNew。
  */
#include "servo_task.h"
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "app_config.h"
#include "app_queues.h"
#include "app_types.h"
#include "app_rov.h"
#include "bsp_pwm.h"

void Servo_Task(void *argument)
{
    (void)argument;
    uint32_t tick = osKernelGetTickCount();
    RovControl_t ctrl = {0};
    const int16_t *cmd[6] = { &ctrl.Servo0, &ctrl.Servo1, &ctrl.Servo2,
                              &ctrl.Servo3, &ctrl.Servo4, &ctrl.Servo5 };

    for (;;)
    {

        (void)xQueuePeek(RovControlQueueHandle, &ctrl, 0);

        for (uint8_t i = 0U; i < BSP_SERVO_COUNT; i++)
        {
            /* TODO: 命令 -1000~1000 → 500~2500us，并加斜率限制防冲击 */
            (void)cmd[i];
            BSP_PWM_SetServo(i, BSP_SERVO_MID_US);
        }
        tick += PERIOD_SERVO_MS;
        osDelayUntil(tick);
    }
}
