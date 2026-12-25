#ifndef MOVE_SAFETY_H
#define MOVE_SAFETY_H
#include <stdbool.h>
#include <math.h>
#include "tasks/move_task.h"
#include "app_config.h"
#include "app_rov.h"

typedef struct {
    uint32_t last_command;
    uint8_t source;
    bool neutral_seen;
} MoveGate_t;

/* 定深的控制、混控和输出刷新采用相同的反馈范围，手动模式仍可用。 */
static inline bool Move_DepthInRange(const PressureMsg_t *sample)
{
    return sample->connect_sta && isfinite(sample->depth) &&
           sample->depth >= DEPTH_MIN_FEEDBACK_M && sample->depth <= DEPTH_MAX_TARGET;
}

static inline uint16_t Move_CheckSafety(MoveGate_t *gate, const RovControl_t *ctrl,
                                        const volatile RovHealth_t *h, uint32_t now,
                                        uint16_t status, bool warmed)
{
    uint16_t block = 0U;
    if (!warmed) { block |= Move_Block_NotArmed; }
    if (!(status & ImuInit) || now - h->imu >= IMU_STALE_MS)
        block |= Move_Block_ImuNotReady;
    if (now - h->control >= CONTROL_STALE_MS ||
        (ctrl->Source && now - h->command >= SOURCE_STALE_MS))
        block |= Move_Block_Stale;
    if ((ctrl->Mode & DeepinControl) &&
        (ctrl->DepthInvalid || !(status & PressureInit) || now - h->pressure >= PRESSURE_STALE_MS ||
         !isfinite(ctrl->PositionZ) || ctrl->PositionZ < DEPTH_MIN_TARGET || ctrl->PositionZ > DEPTH_MAX_TARGET))
        block |= Move_Block_DepthInvalid;

    /* 旧帧不能在传感器恢复、预热结束或控制源切换时自动启动。 */
    if (block || !ctrl->Source || gate->source != ctrl->Source ||
        h->command - gate->last_command >= SOURCE_STALE_MS)
    {
        gate->neutral_seen = false;
    }
    if (!block && ctrl->Source && ctrl->Neutral && h->command != gate->last_command)
    {
        gate->neutral_seen = true;
    }
    gate->source = ctrl->Source;
    gate->last_command = h->command;
    if (!gate->neutral_seen) { block |= Move_Block_Neutral; }
    if (!(ctrl->Mode & RovStart)) { block |= Move_Block_NotStarted; }
    return block;
}
#endif
