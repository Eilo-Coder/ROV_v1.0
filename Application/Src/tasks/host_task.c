/**
  * @file    host_task.c
  * @brief   鲁班猫（MiniPC，USART6）链路任务：收控制帧 -> 投 HostMessageQueue；每 100ms 发一帧遥测应答
  * @note    入口函数 Host_Task 由 CubeMX 在 MX_FREERTOS_Init() 中以 osThreadNew 创建，
  *          函数名必须与 .ioc 的 Entry Function 逐字一致（As external 约定）。
  *          队列由 CubeMX 统一创建，本任务只使用句柄，严禁再次 osMessageQueueNew。
  *          本任务不含协议逻辑：解析/滤波/编码在 Components/Device/MiniPC.c，
  *          这里只做"调一下、转成队列消息、投出去、到点发应答"。
  *
  *          一个循环做四件事（顺序固定）：
  *            1. Host_Receive()          收控制帧，解析结果投 HostMessageQueue
  *            2. Host_CollectTelemetry() 从 IMU / 压力队列取最新姿态、深度、水温
  *            3. Host_SendAck()          每 MINIPC_ACK_PERIOD_MS 发一帧 0xD1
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
#include <string.h>

/* ---------------- 本任务的换算配置 ---------------- */

/** ImuMsg_t 的 roll/pitch/yaw 是弧度（Quaternion.h 的欧拉角就是弧度），协议要「度」。 */
#define HOST_RAD_TO_DEG             57.29577951f

/**
 * PressureMsg_t.temp（int32_t）的小数比例。Pressure_Task 目前还是 TODO，
 * 落实时按它实际填的单位改这里：0.01f = 存的是 2350 表示 23.50℃。
 */
#define HOST_PRESSURE_TEMP_SCALE    0.01f

/* 队列是 1 深的"邮箱"：生产者 xQueueOverwrite，消费者 xQueuePeek */

/* -------------------------------------------------------------------------- */
/* 1. 收：控制帧 -> HostMessageQueue                                           */
/* -------------------------------------------------------------------------- */

/** 把设备层解析结果转成队列消息并发布（只留最新一帧） */
static void Host_Publish(const MiniPC_Ctrl_t *ctrl)
{
    HostReceiveMsg_t msg;

    /* raw[11] 与 HostReceiveMsg_t 的 11 个 uint8 字节一一对应，直接拷 */
    memcpy(&msg, ctrl->raw, sizeof(msg));

    /* 失联时把 8 个运动量清零（避免推进器拿着最后一次的指令一直跑），
     * CtrlStatus / LedCtrl 保留——失联后自稳、灯光应该维持原状 */
    if (!ctrl->linked)
    {
        msg.MoveFront = msg.MoveBack = msg.MoveLeft = msg.MoveRight = 0U;
        msg.MoveLeftTurn = msg.MoveRightTurn = msg.MoveUp = msg.MoveDown = 0U;
    }

    (void)xQueueOverwrite(HostMessageQueueHandle, &msg);
}

/** 收一帧控制指令并发布；没收到新帧也要发布，这样失联后的清零才能刷进队列 */
static void Host_Receive(void)
{
    (void)MiniPC_Data_Check();
    Host_Publish(MiniPC_GetCtrl());
}

/* -------------------------------------------------------------------------- */
/* 2. 采：IMU / 压力队列 -> 遥测结构（真实单位）                                */
/* -------------------------------------------------------------------------- */

/**
 * @brief  从 IMU 队列和压力队列取最新快照，换算成协议要求的物理单位。
 * @note   两个源任务目前都是 TODO（发全 0），这里取不到就用上一次的值，
 *         首次为 0 —— 编码器对 0 是安全的，不会发出乱码。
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

    /* 深度：队列里已经是米（app_config.h 的 DEPTH_*_TARGET 就是米），直接用；
     * 温度：PressureMsg_t.temp 是整数，按 HOST_PRESSURE_TEMP_SCALE 还原成 ℃ */
    tel->depth_m = prs.depth;
    tel->temp_c  = ((float)prs.temp) * HOST_PRESSURE_TEMP_SCALE;

    /* 运动状态位：按当前控制指令生成（失联时自动为 0） */
    tel->motion = MiniPC_MotionBits(MiniPC_GetCtrl());
}

/* -------------------------------------------------------------------------- */
/* 3. 发：每 MINIPC_ACK_PERIOD_MS 一帧 0xD1                                    */
/* -------------------------------------------------------------------------- */

/**
 * @brief  按 tick 计时的周期发送：距上一帧 >= MINIPC_ACK_PERIOD_MS 就发。
 * @note   用 osKernelGetTickCount() 而不是"每 N 次循环计一次"，这样以后把
 *         PERIOD_HOST_MS 从 50 改成 10，发送周期仍然是 100ms，不用动这里。
 *         用 (now - last) 的无符号减法，tick 溢出时也正确。
 */
static void Host_SendAck(void)
{
    static uint32_t      last_tick = 0U;
    static MiniPC_Telemetry_t tel = {0};
    uint32_t now = osKernelGetTickCount();

    if ((now - last_tick) < MINIPC_ACK_PERIOD_MS) { return; }
    last_tick = now;

    Host_CollectTelemetry(&tel);
    (void)MiniPC_SendAck(&tel);   /* 失败只可能是串口忙，统计在 MiniPC_GetStats()->tx_busy */
}

/* -------------------------------------------------------------------------- */
/* 任务入口                                                                    */
/* -------------------------------------------------------------------------- */

void Host_Task(void *argument)
{
    (void)argument;
    uint32_t tick = osKernelGetTickCount();

    for (;;)
    {
        Host_Receive();
        Host_SendAck();

        tick += PERIOD_HOST_MS;
        osDelayUntil(tick);
    }
}
