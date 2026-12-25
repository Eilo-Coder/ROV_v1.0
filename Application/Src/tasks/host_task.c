/**
  * @file    host_task.c
  * @brief   上位机（MiniPC，USART6）链路任务：周期收控制帧、默认每 50 ms 发一帧遥测应答
  * @note    入口函数 HostTaskFunction 由 CubeMX 在 MX_FREERTOS_Init() 中以 osThreadNew 创建，
  *          函数名必须与 .ioc 的 Entry Function 逐字一致（As external 约定）。
  *          本任务不含协议逻辑：解析/滤波/编码在 Components/Device/MiniPC.c，
  *          控制指令由 ControlTask_Function 直接调 MiniPC_GetCtrl() 取，不走队列。
  *
  *          一个循环依次执行（顺序固定）：
  *            1. MiniPC_Data_Check()      收字节、扫帧、解析、更新链路状态
  *            2. Host_SendAck()           每 MINIPC_ACK_PERIOD_MS 发一帧 0xD1
  *            3. 发送待发的 ANO 遥测，忙时留在队列里
  */
#include "host_task.h"
#include "app_period.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "app_config.h"
#include "app_queues.h"
#include "app_types.h"
#include "app_rov.h"
#include "MiniPC.h"
#include "Bmi088.h"
#include <math.h>
#include "task.h"

/* ---------------- 本任务的换算配置 ---------------- */

/** ImuMsg_t 的 roll/pitch/yaw 是弧度（Quaternion.h 的欧拉角就是弧度），协议要「度」。 */
#define HOST_RAD_TO_DEG             57.29577951f

/**
 * PressureMsg_t.temp（int32_t）的小数比例。
 * 0.01f = 存的是 2350 表示 23.50℃。
 */
#define HOST_PRESSURE_TEMP_SCALE    0.01f

/* -------------------------------------------------------------------------- */
/* 1. 采：IMU / 压力队列 -> 遥测结构（真实单位）                                */
/* -------------------------------------------------------------------------- */

volatile uint8_t g_dbg_depth_valid;
volatile float g_dbg_depth_m;

/* D1 没有在线标志。失效时清空深度和水温，绝不把过期深度当成新采样。 */
static void Host_CollectTelemetry(MiniPC_Telemetry_t *tel)
{
    ImuMsg_t imu = {0};
    PressureMsg_t prs = {0};
    RovStatus_t status = {0};
    RovControl_t ctrl = {0};
    (void)xQueuePeek(ImuMessageQueueHandle, &imu, 0);
    (void)xQueuePeek(RovStatusQueueHandle, &status, 0);
    (void)xQueuePeek(RovControlQueueHandle, &ctrl, 0);
    taskENTER_CRITICAL();
    bool online = xQueuePeek(PressureMessageQueueHandle, &prs, 0) &&
                  (App_RovGetStatus() & PressureInit);
    uint32_t stamp = g_rov_health.pressure;
    for (unsigned i = 0; i < 3; ++i) tel->accel[i] = BMI088_Info.Accel[i];
    taskEXIT_CRITICAL();

    tel->yaw_deg   = imu.yaw * HOST_RAD_TO_DEG;
    tel->pitch_deg = imu.pitch * HOST_RAD_TO_DEG;
    tel->roll_deg  = imu.roll * HOST_RAD_TO_DEG;
    bool valid = online && prs.connect_sta && isfinite(prs.depth)
                 && osKernelGetTickCount() - stamp < PRESSURE_STALE_MS;
    tel->depth_m = valid ? prs.depth : 0.0f;
    tel->temp_c = valid ? prs.temp * HOST_PRESSURE_TEMP_SCALE : 0.0f;
    g_dbg_depth_m = tel->depth_m;
    g_dbg_depth_valid = valid;
    tel->voltage = status.Voltage;
    tel->servo[0] = ctrl.Servo0;
    tel->servo[1] = ctrl.Servo1;
    tel->servo[2] = ctrl.Servo2;
    tel->servo[3] = ctrl.Servo3;
    tel->led[0] = ctrl.Led0;
    tel->led[1] = ctrl.Led1;
    tel->motion = ((status.Mode & RovStart) && ctrl.Source == Control_Src_Host)
                  ? MiniPC_MotionBits(MiniPC_GetCtrl()) : 0U;
}

/* UART 正忙时，下一拍用新鲜数据重试。 */
static void Host_SendAck(void)
{
    static uint32_t           last_tick = 0U;
    static MiniPC_Telemetry_t tel = {0};
    uint32_t now = osKernelGetTickCount();

    if ((now - last_tick) < MINIPC_ACK_PERIOD_MS) { return; }

    Host_CollectTelemetry(&tel);
    if (MiniPC_SendAck(&tel)) { last_tick = now; }
}

/* -------------------------------------------------------------------------- */
/* 任务入口                                                                    */
/* -------------------------------------------------------------------------- */

void HostTaskFunction(void *argument)
{
    (void)argument;
    uint32_t tick = osKernelGetTickCount();

    for (;;)
    {
        /* ⚠️ 必须每周期无条件调用：失联判定靠"被调用了多少次"计时，
           只在收到帧时才调会让链路状态永远停在"在线"。 */
        (void)MiniPC_Data_Check();
        g_rov_health.host = osKernelGetTickCount();
        /* 单一发送者，优先 D1。串口忙则保留队首，下一次轮询重试。 */
        Host_SendAck();
        AnoTxPacket_t pkt;
        if (xQueuePeek(netAnoTxQueueHandle, &pkt, 0) == pdTRUE &&
            MiniPC_SendRaw(pkt.data, pkt.len))
        {
            (void)xQueueReceive(netAnoTxQueueHandle, &pkt, 0);
        }

        App_WaitNext(&tick, PERIOD_HOST_MS);
    }
}
