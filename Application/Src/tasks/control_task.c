/**
 * @file    control_task.c
 * @brief   输入汇聚与模式仲裁：把三路遥控/上位机指令归一化为统一的 RovControl_t。
 * @note    入口函数 ControlTask_Function 由 CubeMX 在 MX_FREERTOS_Init() 中以 osThreadNew 创建，
 *          函数名必须与 .ioc 的 Entry Function 一致。
 *          队列由 CubeMX 统一创建，本任务只使用句柄，不重复创建。
 *
 * @details 控制源优先级：SBUS 遥控器 > ANO 遥控 > 上位机（MiniPC）。
 *          高优先级源在线时直接接管；全部离线时清零输出并撤掉解锁位。
 *          这样上位机异常时用物理遥控器即可接管，断缆时推进器停转。
 *
 *          上位机的「界面控制模式」和「手柄模式」对本任务没有区别：
 *          两种模式的指令都写入同一个 0xC1 帧的相同字节，走同一条映射路径。
 */
#include "control_task.h"
#include "app_period.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"
#include <string.h>
#include <stdlib.h>
#include <math.h>
#include "app_config.h"
#include "app_queues.h"
#include "app_types.h"
#include "app_rov.h"
#include "move_safety.h"
#include "MiniPC.h"
#include "Attitude.h"

/* ========================== 内部函数 ========================== */

/**
 * @brief 把速度指令钳位到 ±CMD_SPEED_LIMIT。
 * @param v 待限幅的指令值。
 * @return 限幅后的 16 位有符号指令。
 */
static int16_t Control_Clamp(int32_t v)
{
    if (v >  (int32_t)CMD_SPEED_LIMIT) { return (int16_t)CMD_SPEED_LIMIT; }
    if (v < -(int32_t)CMD_SPEED_LIMIT) { return (int16_t)(-CMD_SPEED_LIMIT); }
    return (int16_t)v;
}

/**
 * @brief 把定深目标钳位到 [DEPTH_MIN_TARGET, DEPTH_MAX_TARGET]。
 * @param d 目标深度（m）。
 * @return 限幅后的目标深度（m）。
 */
static float Control_ClampDepth(float d)
{
    if (!isfinite(d) || d < DEPTH_MIN_TARGET) { return DEPTH_MIN_TARGET; }
    if (d > DEPTH_MAX_TARGET) { return DEPTH_MAX_TARGET; }
    return d;
}

/* 定深目标按控制周期积分，满杆也只移动一个周期允许的距离。 */
static float Control_StepDepth(float depth, int32_t down)
{
    float scale = (float)Control_Clamp(down) / (float)CMD_SPEED_LIMIT;
    return Control_ClampDepth(depth + scale * DEPTH_TARGET_RATE_MPS * PERIOD_CONTROL_MS * 0.001f);
}

/* 受阻时不无限累积潜深。偏离目标时仍保留原定深点，反打立即允许。 */
static float Control_LimitDepthLead(float old, float requested, float measured)
{
    if (requested > old)
        return fminf(requested, fmaxf(old, measured + DEPTH_MAX_LEAD_M));
    if (requested < old)
        return fmaxf(requested, fminf(old, measured - DEPTH_MAX_LEAD_M));
    return old;
}

static float Control_WrapYaw(float deg)
{
    if (!isfinite(deg)) return 0.0f;
    deg = fmodf(deg, 360.0f);
    if (deg > 180.0f) deg -= 360.0f;
    if (deg <= -180.0f) deg += 360.0f;
    return deg;
}

/* 切入时只捕获一次。持续转向只在目标尚未过度超前时累加，松杆不随测量漂移。
   手动偏航杆在航向保持期间直接生效，并把保持目标移到当前航向，
   这样平移中仍可转向，松杆后保持新航向而不是转回旧目标。 */
static void Control_Yaw(RovControl_t *ctrl, uint16_t previous, int32_t turn, int32_t manual)
{
    const uint16_t mask = RovStart | YawControl;
    float heading = Control_WrapYaw(Attitude_Info.yaw_deg);
    if ((ctrl->Mode & mask) != mask)
    {
        ctrl->AngleYaw = heading;
        ctrl->SpeedYaw = Control_Clamp(manual);
        return;
    }
    if (manual != 0)
    {
        ctrl->AngleYaw = heading;
        ctrl->SpeedYaw = Control_Clamp(manual);
        return;
    }
    ctrl->SpeedYaw = 0;
    if ((previous & mask) != mask) ctrl->AngleYaw = heading;
    if (!turn) return;
    float step = Control_Clamp(turn) * (YAW_TARGET_RATE_DPS / CMD_SPEED_LIMIT)
               * (PERIOD_CONTROL_MS * 0.001f);
    float lead = Control_WrapYaw(ctrl->AngleYaw - heading);
    float room = YAW_MAX_LEAD_DEG - copysignf(1.0f, step) * lead;
    if (room > 0.0f)
        ctrl->AngleYaw = Control_WrapYaw(ctrl->AngleYaw + copysignf(fminf(room, fabsf(step)), step));
}

/* ---------- 各控制源的字段映射 ---------- */

/**
 * @brief 把 SBUS 遥控器通道映射为统一控制命令。
 * @param sbus SBUS 通道数据，原始值 0~2047，中位约 1024。
 * @param ctrl 输出的控制命令。
 * @note  各通道先减去中位 1024 转为有符号量；CH5 / CH7 的拨杆阈值
 *        与具体遥控器型号相关，更换遥控器后需复核。
 */
static void Control_FromSbus(const SbusMsg_t *sbus, RovControl_t *ctrl)
{
    uint16_t previous = ctrl->Mode;
    int32_t ch1 = (int32_t)sbus->CH1 - 1024;   /* 左右平移 */
    int32_t ch2 = (int32_t)sbus->CH2 - 1024;   /* 前后     */
    int32_t ch3 = (int32_t)sbus->CH3 - 1024;   /* 垂向     */
    int32_t ch4 = (int32_t)sbus->CH4 - 1024;   /* 偏航     */

    /* 与回中判据保持一致，避免拨杆解锁时把中位偏移送给推进器。 */
    if (abs(ch1) <= 60) { ch1 = 0; }
    if (abs(ch2) <= 60) { ch2 = 0; }
    if (abs(ch3) <= 60) { ch3 = 0; }
    if (abs(ch4) <= 60) { ch4 = 0; }
    ctrl->SpeedX = Control_Clamp(ch1);
    ctrl->SpeedY = Control_Clamp(ch2);

    /* CH5：三档拨杆决定解锁与航向保持；>1600 解锁+航向，>600 仅解锁 */
    ctrl->Mode &= (uint16_t)~(RovStart | YawControl);
    if (sbus->CH5 > 1600)
    {
        ctrl->Mode |= (uint16_t)(RovStart | YawControl);
    }
    else if (sbus->CH5 > 600)
    {
        ctrl->Mode |= (uint16_t)RovStart;
    }

    /* CH7：居中=仅姿态保持，上拨=姿态+定深 */
    ctrl->Mode &= (uint16_t)~(PitchRollControl | DeepinControl);
    if (sbus->CH7 > 1600)
    {
        ctrl->Mode |= (uint16_t)(PitchRollControl | DeepinControl);
    }
    else if ((sbus->CH7 > 900) && (sbus->CH7 < 1150))
    {
        ctrl->Mode |= (uint16_t)PitchRollControl;
    }

    /* 定深时 CH3 累加深度目标，否则作为垂向速度 */
    if (((ctrl->Mode & DeepinControl) != 0U) && ((ctrl->Mode & RovStart) != 0U))
    {
        ctrl->PositionZ = Control_StepDepth(ctrl->PositionZ, ch3);
        ctrl->SpeedZ    = 0;
    }
    else
    {
        ctrl->SpeedZ = Control_Clamp(ch3);
    }

    Control_Yaw(ctrl, previous, ch4, ch4 / 3);

    ctrl->AnglePitch = 0.0f;
    ctrl->AngleRoll  = 0.0f;

    /* ---- 舵机 ----
       CH6 拨杆边沿触发抓爪开合：推到一侧翻转状态，输出 -300 / +100。
       CH8 在 ±900 内作为 Servo1 输出，超出范围回中位 0。
       通道值先减 1024 转成相对中值，使输出以 0 为中心。 */
    {
        static uint8_t claw_closed = 0U;
        static uint8_t last_dir    = 0U;   /* 0=中位 1=上拨 2=下拨 */
        int32_t ch6 = (int32_t)sbus->CH6 - 1024;
        int32_t ch8 = (int32_t)sbus->CH8 - 1024;
        uint8_t dir = 0U;

        if ((ch6 > 400) && (ch6 < 900))       { dir = 1U; }
        else if ((ch6 < -400) && (ch6 > -900)) { dir = 2U; }

        if ((dir != 0U) && (dir != last_dir))
        {
            claw_closed = (uint8_t)(claw_closed == 0U ? 1U : 0U);
        }
        last_dir = dir;

        ctrl->Servo0 = (claw_closed != 0U) ? -300 : 100;
        ctrl->Servo1 = (((ch8 < 900) && (ch8 > -900)) ? Control_Clamp(ch8) : 0);
        /* Servo2~5：SBUS 没有对应通道，保持中位 0 */
    }
}

/**
 * @brief 把 ANO 遥控帧映射为统一控制命令。
 * @param ano ANO 遥控数据，CH1~CH4 已是 ±1000 的成品值。
 * @param ctrl 输出的控制命令。
 * @note  lock 字段决定是否解锁；其余字段只做限幅后透传。
 */
static void Control_FromAno(const AnoRemoteMsg_t *ano, RovControl_t *ctrl)
{
    uint16_t previous = ctrl->Mode;
    ctrl->Mode &= (uint16_t)~RovStart;
    if (ano->lock != 0U)
    {
        ctrl->Mode |= (uint16_t)RovStart;
    }

    ctrl->SpeedX = Control_Clamp(ano->CH1);
    ctrl->SpeedY = Control_Clamp(ano->CH2);
    /* 2603 ANO 的 CH3 正向上，CH4 正向右。 */
    ctrl->SpeedZ = Control_Clamp(-(int32_t)ano->CH3);
    Control_Yaw(ctrl, previous, -(int32_t)ano->CH4, -(int32_t)ano->CH4 / 3);

    ctrl->AnglePitch = 0.0f;
    ctrl->AngleRoll  = 0.0f;
    ctrl->PositionZ  = Control_ClampDepth(ctrl->PositionZ);

    ctrl->Led0 = (uint8_t)((ano->Led0 > 100) ? 100 : ((ano->Led0 < 0) ? 0 : ano->Led0));
    ctrl->Led1 = (uint8_t)((ano->Led1 > 100) ? 100 : ((ano->Led1 < 0) ? 0 : ano->Led1));

    /* 舵机：ANO 帧自带 6 路舵机通道，限幅后透传 */
    ctrl->Servo0 = Control_Clamp(ano->Servo0);
    ctrl->Servo1 = Control_Clamp(ano->Servo1);
    ctrl->Servo2 = Control_Clamp(ano->Servo2);
    ctrl->Servo3 = Control_Clamp(ano->Servo3);
    ctrl->Servo4 = Control_Clamp(ano->Servo4);
    ctrl->Servo5 = Control_Clamp(ano->Servo5);
}

/**
 * @brief 把上位机（MiniPC）控制帧映射为统一控制命令。
 * @param hc 上位机控制数据，四个轴向量已是 ±1000 的成品值。
 * @param ctrl 输出的控制命令。
 * @note  设备层已按 C1 运动量程映射到 ±1000、一阶低通与死区处理，
 *        本层负责符号、模式仲裁及闭环目标更新。
 *        运动帧过期（motion_valid = 0）时撤掉 RovStart，防止推进器继续执行最后一帧指令。
 */
static void Control_FromHost(const MiniPC_Ctrl_t *hc, RovControl_t *ctrl)
{
    uint16_t previous = ctrl->Mode;
    ctrl->Mode = 0U;

    ctrl->Led0 = ctrl->Led1 = (uint8_t)(((uint32_t)hc->light * 100U + 127U) / 255U);
    /* 定深/自稳打开时四轴回中仍是合法保持帧，不能当作撤掉解锁的模式切换。 */
    if (!hc->motion_valid || (hc->neutral && !hc->depth_hold && !hc->stabilize))
    {
        ctrl->SpeedX = ctrl->SpeedY = ctrl->SpeedZ = ctrl->SpeedYaw = 0;
        ctrl->PositionZ = Control_ClampDepth(ctrl->PositionZ);
        ctrl->AngleYaw = Attitude_Info.yaw_deg;
        return;
    }

    ctrl->Mode |= (uint16_t)RovStart;

    /* 回中帧只保留闭环模式，四轴一律归零，避免在异常数据下沿用旧推力。 */
    const int32_t forward  = hc->neutral ? 0 : hc->forward;
    const int32_t strafe   = hc->neutral ? 0 : hc->strafe;
    const int32_t yawrate  = hc->neutral ? 0 : hc->yawrate;
    const int32_t vertical = hc->neutral ? 0 : hc->vertical;

    /* 四个轴向量已经是 ±1000 的成品值，直接限幅即可 */
    ctrl->SpeedX = Control_Clamp(strafe);     /* 平移：正 = 右 */
    ctrl->SpeedY = Control_Clamp(forward);    /* 前后：正 = 前进 */
    /* 协议仍按上升/右转为正解码。进入 2603 混控坐标时只翻转一次。 */
    ctrl->SpeedZ = Control_Clamp(-vertical);

    /* 2603 HostEn 分支，B9.0 定深、B9.1 调平，平移期间定向。 */
    if (hc->depth_hold) ctrl->Mode |= DeepinControl;
    if (hc->stabilize) ctrl->Mode |= PitchRollControl;
    if (forward || strafe) ctrl->Mode |= YawControl;
    Control_Yaw(ctrl, previous, -yawrate, -yawrate);

    /* 垂向：定深时上位机给的是深度增量，否则是垂向速度 */
    if ((ctrl->Mode & DeepinControl) != 0U)
    {
        ctrl->PositionZ = Control_StepDepth(ctrl->PositionZ, -vertical);
        ctrl->SpeedZ    = 0;
    }
    else
    {
        ctrl->PositionZ = Control_ClampDepth(ctrl->PositionZ);
    }

    ctrl->AnglePitch = 0.0f;
    ctrl->AngleRoll  = 0.0f;

}

/* ========================== 任务入口 ========================== */

void ControlTask_Function(void *argument)
{
    (void)argument;

    uint32_t tick = osKernelGetTickCount();          /* 周期调度基准时刻 */
    RovControl_t     ctrl  = {0};                    /* 仲裁后的统一控制命令 */
    SbusMsg_t        sbus  = {0};                    /* SBUS 输入缓存 */
    AnoRemoteMsg_t   ano   = {0};                    /* ANO 输入缓存 */
    uint8_t last_src = Control_Src_None;
    PressureMsg_t depth = {0};

    for (;;)
    {
        /* 高优先级任务可能抢占。压力、时间戳和在线状态必须来自同一拍。 */
        taskENTER_CRITICAL();
        bool has_depth = xQueuePeek(PressureMessageQueueHandle, &depth, 0) &&
                         (App_RovGetStatus() & PressureInit);
        uint32_t depth_tick = g_rov_health.pressure;
        (void)xQueuePeek(SbusMessageQueueHandle, &sbus, 0);
        (void)xQueuePeek(AnoRemoteRxQueueHandle, &ano, 0);
        MiniPC_Ctrl_t hc = *MiniPC_GetCtrl();
        uint32_t ano_tick = g_rov_health.ano;
        uint32_t sbus_tick = g_rov_health.sbus;
        taskEXIT_CRITICAL();
        uint32_t now = osKernelGetTickCount();
        uint8_t src = Control_Src_None;
        uint32_t stamp = 0U;
        if (sbus.Connect && now - sbus_tick < SOURCE_STALE_MS)
        {
            src = Control_Src_Sbus;
            stamp = sbus_tick;
        }
        else if (ano.Connect && now - ano_tick < SOURCE_STALE_MS)
        {
            src = Control_Src_Ano;
            stamp = ano_tick;
        }
        else if (hc.motion_valid && now - hc.motion_tick < SOURCE_STALE_MS)
        {
            src = Control_Src_Host;
            stamp = hc.motion_tick;
        }

        if (src != last_src || !src || stamp - g_rov_health.command >= SOURCE_STALE_MS)
        {
            memset(&ctrl, 0, sizeof(ctrl));
            ctrl.AngleYaw = Attitude_Info.yaw_deg;
        }
        last_src = src;
        ctrl.Source = src;
        ctrl.Neutral = 0U;
        uint16_t old_mode = ctrl.Mode;
        float old_depth = ctrl.PositionZ;
        switch (src)
        {
            case Control_Src_Sbus:
                Control_FromSbus(&sbus, &ctrl);
                ctrl.Neutral = sbus.CH5 <= 600 && abs(sbus.CH1 - 1024) <= 60 &&
                               abs(sbus.CH2 - 1024) <= 60 && abs(sbus.CH3 - 1024) <= 60 &&
                               abs(sbus.CH4 - 1024) <= 60;
                break;
            case Control_Src_Ano:
                Control_FromAno(&ano, &ctrl);
                ctrl.Neutral = !ano.lock && !ano.CH1 && !ano.CH2 && !ano.CH3 && !ano.CH4;
                break;
            case Control_Src_Host:
                Control_FromHost(&hc, &ctrl);
                ctrl.Neutral = hc.neutral;
                break;
            default:
                if (hc.linked)
                {
                    ctrl.Led0 = ctrl.Led1 = (uint8_t)((hc.light * 100U + 127U) / 255U);
                }
                break;
        }
        /* 切入定深时从实测深度起步，避免沿用上一控制源的目标。 */
        const uint16_t depth_mask = RovStart | DeepinControl;
        bool usable = has_depth && now - depth_tick < PRESSURE_STALE_MS && Move_DepthInRange(&depth);
        ctrl.DepthInvalid = (ctrl.Mode & DeepinControl) && !usable;
        /* 即使下一毫秒传感器恢复，也不能执行未捕获有效目标的定深命令。 */
        if (ctrl.DepthInvalid) ctrl.Mode &= (uint16_t)~RovStart;
        if ((old_mode & depth_mask) != depth_mask || (ctrl.Mode & depth_mask) != depth_mask)
        {
            ctrl.PositionZ = usable ? Control_ClampDepth(depth.depth) : DEPTH_MIN_TARGET;
        }
        else
        {
            ctrl.PositionZ = Control_LimitDepthLead(old_depth, ctrl.PositionZ, depth.depth);
        }
        ctrl.Mode &= (uint16_t)~FuzzyDepth;
        if (USE_FUZZY_DEPTH && (ctrl.Mode & DeepinControl)) ctrl.Mode |= FuzzyDepth;
        taskENTER_CRITICAL();
        (void)xQueueOverwrite(RovControlQueueHandle, &ctrl);
        g_rov_health.command = stamp;
        g_rov_health.control = now;
        taskEXIT_CRITICAL();
        App_WaitNext(&tick, PERIOD_CONTROL_MS);
    }
}
