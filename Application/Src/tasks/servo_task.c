/**
  * @file    servo_task.c
  * @brief   六路舵机输出任务 —— 从控制队列取命令，按解锁状态决定哪些路生效
  * @note    入口函数 ServoTaskFunction 由 CubeMX 在 MX_FREERTOS_Init() 中以 osThreadNew 创建，
  *          函数名必须与 .ioc 的 Entry Function 逐字一致（As external 约定）。
  *          队列由 CubeMX 统一创建，本任务只使用句柄，严禁再次 osMessageQueueNew。
  *
  *          沿用旧工程约定：
  *            - 前四路（Servo0~3）只在 RovStart（解锁）时跟随命令；未解锁保持上次值
  *            - 后两路（Servo4~5）始终跟随命令（旧工程是云台/辅助机构）
  *            - 命令 → 脉宽的限幅/低通/零位映射在设备层 Servo.c，本任务不重复实现
  */
#include "servo_task.h"
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "app_config.h"
#include "app_queues.h"
#include "app_types.h"
#include "app_rov.h"
#include "Servo.h"

void ServoTaskFunction(void *argument)
{
    (void)argument;
    uint32_t tick = osKernelGetTickCount();
    RovControl_t ctrl = {0};
    int16_t      cmd[6] = {0, 0, 0, 0, 0, 0};   /* 保持上次值，未解锁时前四路冻结 */

    Servo_Init();

    for (;;)
    {
        (void)xQueuePeek(RovControlQueueHandle, &ctrl, 0);

        /* 前四路：解锁才更新；后两路：始终更新 */
        if ((ctrl.Mode & RovStart) != 0U)
        {
            cmd[0] = ctrl.Servo0;
            cmd[1] = ctrl.Servo1;
            cmd[2] = ctrl.Servo2;
            cmd[3] = ctrl.Servo3;
        }
        cmd[4] = ctrl.Servo4;
        cmd[5] = ctrl.Servo5;

        Servo_Update(cmd);

        tick += PERIOD_SERVO_MS;
        osDelayUntil(tick);
    }
}
