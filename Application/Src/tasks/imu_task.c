/* 校准期间让出 CPU。只有校准通过并发布首个有效姿态后，才允许输出。 */
#include "imu_task.h"
#include "app_period.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "app_config.h"
#include "app_queues.h"
#include "app_types.h"
#include "app_rov.h"
#include "bsp_gpio.h"
#include "bsp_spi.h"
#include "Bmi088.h"
#include "Attitude.h"

/** @brief IMU 传感器是否已成功初始化（0=不在线，1=在线）。 */
volatile uint8_t g_dbg_imu_sensor_ok;

void ImuTaskFunction(void *argument)
{
    (void)argument;
    ImuMsg_t msg = {0};
    for (;;)
    {
        App_RovResetStatus(ImuInit);
        g_dbg_imu_sensor_ok = 0U;
        BMI088_Info.Offsets_Init = false;
        if (BMI088_Init() != (uint8_t)BMI088_NO_ERROR)
        {
            osDelay(500U);
            continue;
        }
        g_dbg_imu_sensor_ok = 1U;
        if (BMI088_CalibrateGyro(IMU_CALI_MAX_RETRY) == 0U)
        {
            osDelay(500U);
            continue;
        }

        Attitude_Init();
        uint32_t tick = osKernelGetTickCount();
        unsigned failed = 0;
        while (failed < 5U)
        {
            if (BMI088_Info_Update(&BMI088_Info))
            {
                failed = 0U;
                Attitude_Update(BMI088_Info.Gyro, BMI088_Info.Accel, PERIOD_IMU_MS * 0.001f);
                msg.roll  = Attitude_Info.roll_rad;
                msg.pitch = Attitude_Info.pitch_rad;
                msg.yaw   = Attitude_Info.yaw_rad;
                msg.temp  = BMI088_Info.Temperature;
                (void)xQueueOverwrite(ImuMessageQueueHandle, &msg);
                g_rov_health.imu = osKernelGetTickCount();
                if (!(App_RovGetStatus() & ImuInit)) { App_RovSetStatus(ImuInit); }
            }
            else if (++failed == 5U)
            {
                App_RovResetStatus(ImuInit);
                g_dbg_imu_sensor_ok = 0U;
                osDelay(500U);
                break;
            }
            App_WaitNext(&tick, PERIOD_IMU_MS);
        }
    }
}
