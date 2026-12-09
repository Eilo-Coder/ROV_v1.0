/**
  * @file    host_task.c
  * @brief   上位机（MiniPC，USART6）链路任务：周期收控制帧、每 100ms 发一帧遥测应答
  * @note    入口函数 HostTaskFunction 由 CubeMX 在 MX_FREERTOS_Init() 中以 osThreadNew 创建，
  *          函数名必须与 .ioc 的 Entry Function 逐字一致（As external 约定）。
  *          本任务不含协议逻辑：解析/滤波/编码在 Components/Device/MiniPC.c，
  *          控制指令由 ControlTask_Function 直接调 MiniPC_GetCtrl() 取，不走队列。
  *
  *          一个循环做两件事（顺序固定）：
  *            1. MiniPC_Data_Check()      收字节、扫帧、解析、更新链路状态
  *            2. Host_SendAck()           每 MINIPC_ACK_PERIOD_MS 发一帧 0xD1
  */
#include "host_task.h"
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "app_config.h"
#include "app_queues.h"
#include "app_types.h"
#include "app_rov.h"
#include "MiniPC.h"

/* ---------------- 本任务的换算配置 ---------------- */

/** ImuMsg_t 的 roll/pitch/yaw 是弧度（Quaternion.h 的欧拉角就是弧度），协议要「度」。 */
#define HOST_RAD_TO_DEG             57.29577951f

/**
 * PressureMsg_t.temp（int32_t）的小数比例。
 * PressureTaskFunction 目前还是 TODO，落实时按它实际填的单位改这里：
 * 0.01f = 存的是 2350 表示 23.50℃。
 */
#define HOST_PRESSURE_TEMP_SCALE    0.01f

/* -------------------------------------------------------------------------- */
/* 1. 采：IMU / 压力队列 -> 遥测结构（真实单位）                                */
/* -------------------------------------------------------------------------- */

/**
 * @brief  从 IMU 队列和压力队列取最新快照，换算成协议要求的物理单位。
 * @note   取不到数据时保持上一次的值，首次为 0 —— 编码器对 0 是安全的，不会发出乱码。
 */
static void Host_CollectTelemetry(MiniPC_Telemetry_t *tel)
{
    ImuMsg_t      imu = {0};
    PressureMsg_t prs = {0};

    (void)xQueuePeek(ImuMessageQueueHandle,      &imu, 0);
    (void)xQueuePeek(PressureMessageQueueHandle, &prs, 0);

    /* 姿态：弧度 -> 度。-180~180 和 0~360 两种范围编码器都能吃（最多到 54000 < 65535） */
    tel->yaw_deg   = imu.yaw * HOST_RAD_TO_DEG;
    tel->pitch_deg = imu.pitch * HOST_RAD_TO_DEG;
    tel->roll_deg  = imu.roll * HOST_RAD_TO_DEG;

    /* 深度：队列里已经是米，直接用；
     * 温度：PressureMsg_t.temp 是整数，按 HOST_PRESSURE_TEMP_SCALE 还原成 ℃ */
    tel->depth_m = prs.depth;
    tel->temp_c  = ((float)prs.temp) * HOST_PRESSURE_TEMP_SCALE;

    /* 运动状态位：按当前控制指令生成（失联时自动为 0） */
    tel->motion = MiniPC_MotionBits(MiniPC_GetCtrl());
}

/* -------------------------------------------------------------------------- */
/* 2. 发：每 MINIPC_ACK_PERIOD_MS 一帧 0xD1                                    */
/* -------------------------------------------------------------------------- */

/**
 * @brief  按 tick 计时的周期发送：距上一帧 >= MINIPC_ACK_PERIOD_MS 就发。
 * @note   用 osKernelGetTickCount() 而不是"每 N 次循环计一次"，这样以后把
 *         PERIOD_HOST_MS 从 50 改成 10，发送周期仍然是 100ms，不用动这里。
 *         用 (now - last) 的无符号减法，tick 溢出时也正确。
 */
static void Host_SendAck(void)
{
    static uint32_t           last_tick = 0U;
    static MiniPC_Telemetry_t tel = {0};
    uint32_t now = osKernelGetTickCount();

    if ((now - last_tick) < MINIPC_ACK_PERIOD_MS) { return; }
    last_tick = now;

    Host_CollectTelemetry(&tel);
    (void)MiniPC_SendAck(&tel);   /* 失败只可能是串口忙，丢一帧不影响下一帧 */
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
        Host_SendAck();

        tick += PERIOD_HOST_MS;
        osDelayUntil(tick);
    }
}
