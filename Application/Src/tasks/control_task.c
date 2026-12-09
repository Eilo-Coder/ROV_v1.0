/**
 * @file    control_task.c
 * @brief   输入汇聚与模式仲裁（全系统主干枢纽）
 * @note    入口函数 ControlTask_Function 由 CubeMX 在 MX_FREERTOS_Init() 中以 osThreadNew 创建，
 *          函数名必须与 .ioc 的 Entry Function 逐字一致（As external 约定）。
 *          队列由 CubeMX 统一创建，本任务只使用句柄，严禁再次 osMessageQueueNew。
 *
 * @details
 *          ┌──────────────── 控制源优先级 ────────────────
 *          SBUS 遥控器  >  ANO 遥控  >  上位机（MiniPC）
 *          高优先级源在线时直接接管，低优先级源被忽略；全部离线时输出清零并停机。
 *          这是"物理遥控器永远能救回来"的安全设计 —— 上位机跑飞时拔掉网线、
 *          拿起遥控器就能接管。
 *
 *          ┌──────────────── ⚠️ 关于"界面控制模式 vs 手柄模式" ────────────────
 *          这两种模式是**上位机 PC 端**的概念，下位机**完全不知道**它们的区别。
 *          无论上位机处于哪种模式，最终都写进**同一个 0xC1 帧的同 11 个字节**，
 *          下位机收到后走完全相同的路径。
 *          所以"界面点按钮能控电机 + 手柄也能控"这个需求，
 *          **只要上位机把指令填进 0xC1 帧，下位机这一侧不需要任何改动就同时支持**。
 */
#include "control_task.h"
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "app_config.h"
#include "app_queues.h"
#include "app_types.h"
#include "app_rov.h"
#include "MiniPC.h"
#include "Attitude.h"

/* ========================== 控制源 ========================== */

/** @brief 仲裁后生效的控制源。 */
typedef enum
{
    Control_Src_None = 0,   /**< 全部离线，输出清零 */
    Control_Src_Sbus,       /**< SBUS 遥控器 */
    Control_Src_Ano,        /**< ANO 遥控 */
    Control_Src_Host,       /**< 上位机（MiniPC / 鲁班猫） */
} Control_Source_e;

/* ========================== 内部函数 ========================== */

/**
 * @brief  把一个值钳位到 ±CMD_SPEED_LIMIT。
 */
static int16_t Control_Clamp(int32_t v)
{
    if (v >  (int32_t)CMD_SPEED_LIMIT) { return (int16_t)CMD_SPEED_LIMIT; }
    if (v < -(int32_t)CMD_SPEED_LIMIT) { return (int16_t)(-CMD_SPEED_LIMIT); }
    return (int16_t)v;
}

/**
 * @brief  把定深目标钳位到 [DEPTH_MIN_TARGET, DEPTH_MAX_TARGET]。
 */
static float Control_ClampDepth(float d)
{
    if (d < DEPTH_MIN_TARGET) { return DEPTH_MIN_TARGET; }
    if (d > DEPTH_MAX_TARGET) { return DEPTH_MAX_TARGET; }
    return d;
}

/* ---------- 各控制源的字段映射 ---------- */

/**
 * @brief  SBUS 遥控器 -> RovControl_t
 * @note  SBUS 通道原始值 0~2047，中位约 1024。这里先减去中位再乘系数，
 *        与旧工程 ControlTask.c 的 SBUS 分支保持一致（系数取自旧代码）。
 *        ⚠️ CH5 / CH7 的模式切换阈值同样照搬旧工程，换遥控器后必须复核。
 */
static void Control_FromSbus(const SbusMsg_t *sbus, RovControl_t *ctrl)
{
    int32_t ch1 = (int32_t)sbus->CH1 - 1024;   /* 左右平移 */
    int32_t ch2 = (int32_t)sbus->CH2 - 1024;   /* 前后     */
    int32_t ch3 = (int32_t)sbus->CH3 - 1024;   /* 垂向     */
    int32_t ch4 = (int32_t)sbus->CH4 - 1024;   /* 偏航     */

    ctrl->SpeedX = Control_Clamp(ch1);
    ctrl->SpeedY = Control_Clamp(ch2);

    /* CH5：三档拨杆决定解锁与航向保持（旧工程阈值：<400 锁 / >600 解锁+航向） */
    ctrl->Mode &= (uint16_t)~(RovStart | YawControl);
    if (sbus->CH5 > 1600U)
    {
        ctrl->Mode |= (uint16_t)(RovStart | YawControl);
    }
    else if (sbus->CH5 > 600U)
    {
        ctrl->Mode |= (uint16_t)RovStart;
    }

    /* CH7：组合切换姿态保持与深度保持（旧工程：居中=仅姿态 / >600=姿态+定深） */
    ctrl->Mode &= (uint16_t)~(PitchRollControl | DeepinControl);
    if (sbus->CH7 > 1600U)
    {
        ctrl->Mode |= (uint16_t)(PitchRollControl | DeepinControl);
    }
    else if ((sbus->CH7 > 900U) && (sbus->CH7 < 1150U))
    {
        ctrl->Mode |= (uint16_t)PitchRollControl;
    }

    /* 定深时 CH3 累加深度目标，否则作为垂向速度 */
    if (((ctrl->Mode & DeepinControl) != 0U) && ((ctrl->Mode & RovStart) != 0U))
    {
        ctrl->PositionZ = Control_ClampDepth(ctrl->PositionZ + (float)ch3 / 1200.0f);
        ctrl->SpeedZ    = 0;
    }
    else
    {
        ctrl->SpeedZ = Control_Clamp(ch3);
        /* 不定深时把深度目标回落到最小值，这样下次重新开启定深时
           从最浅处起步，而不是停在一个陈旧的目标上。 */
        ctrl->PositionZ = DEPTH_MIN_TARGET;
    }

    /* 航向保持时 CH4 累加航向目标，否则作为偏航速度 */
    if ((ctrl->Mode & YawControl) != 0U)
    {
        ctrl->AngleYaw += (float)ch4 / 600.0f;
        while (ctrl->AngleYaw >  180.0f) { ctrl->AngleYaw -= 360.0f; }
        while (ctrl->AngleYaw <= -180.0f) { ctrl->AngleYaw += 360.0f; }
        ctrl->SpeedYaw = 0;
    }
    else
    {
        ctrl->AngleYaw = Attitude_Info.yaw_deg;
        ctrl->SpeedYaw = Control_Clamp(ch4 / 3);
    }

    ctrl->AnglePitch = 0.0f;
    ctrl->AngleRoll  = 0.0f;

    /* ---- 舵机（照旧工程 SBUS 分支）----
       CH6 拨杆边缘触发抓爪开合：推到一边翻转状态，输出 -300 / +100。
       ⚠️ 旧工程这里 `Servo1 = 0` 少写花括号导致永远不可达，本实现修正：
          CH8 在 ±900 内才作为 Servo1 输出，超出则回 0。
       通道值先减 1024 转成"相对中值"，对齐旧工程的 0 中心量纲。 */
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
 * @brief  ANO 遥控 -> RovControl_t
 * @note  AnoRemoteMsg_t 的 CH1~CH4 已经是 ±1000 的成品值（旧工程同样直接乘 SpeedLimit），
 *        所以这里只做限幅。lock 字段决定是否解锁。
 */
static void Control_FromAno(const AnoRemoteMsg_t *ano, RovControl_t *ctrl)
{
    ctrl->Mode &= (uint16_t)~RovStart;
    if (ano->lock != 0U)
    {
        ctrl->Mode |= (uint16_t)RovStart;
    }

    ctrl->SpeedX = Control_Clamp(ano->CH1);
    ctrl->SpeedY = Control_Clamp(ano->CH2);
    ctrl->SpeedZ = Control_Clamp(ano->CH3);

    /* AnoRemoteMsg_t 没有独立的航向保持开关，这里沿用旧工程的做法：
       航向保持由上层在进入本分支前已经置好的 YawControl 位决定。
       ⚠️ 不要在这里先清 YawControl 再判断它 —— 那样条件恒为假，航向保持永远不生效。 */
    if ((ctrl->Mode & YawControl) != 0U)
    {
        ctrl->AngleYaw += (float)ano->CH4 / 600.0f;
        while (ctrl->AngleYaw >  180.0f) { ctrl->AngleYaw -= 360.0f; }
        while (ctrl->AngleYaw <= -180.0f) { ctrl->AngleYaw += 360.0f; }
        ctrl->SpeedYaw = 0;
    }
    else
    {
        ctrl->AngleYaw = Attitude_Info.yaw_deg;
        ctrl->SpeedYaw = Control_Clamp(ano->CH4 / 3);
    }

    ctrl->AnglePitch = 0.0f;
    ctrl->AngleRoll  = 0.0f;
    ctrl->PositionZ  = Control_ClampDepth(ctrl->PositionZ);

    ctrl->Led0 = (uint8_t)((ano->Led0 > 100) ? 100 : ((ano->Led0 < 0) ? 0 : ano->Led0));
    ctrl->Led1 = (uint8_t)((ano->Led1 > 100) ? 100 : ((ano->Led1 < 0) ? 0 : ano->Led1));

    /* 舵机：ANO 遥控帧直接带 6 路舵机通道，原样透传（旧工程同样直传） */
    ctrl->Servo0 = Control_Clamp(ano->Servo0);
    ctrl->Servo1 = Control_Clamp(ano->Servo1);
    ctrl->Servo2 = Control_Clamp(ano->Servo2);
    ctrl->Servo3 = Control_Clamp(ano->Servo3);
    ctrl->Servo4 = Control_Clamp(ano->Servo4);
    ctrl->Servo5 = Control_Clamp(ano->Servo5);
}

/**
 * @brief  上位机（MiniPC） -> RovControl_t
 * @note  ⚠️ 这里**没有**照抄旧工程的 `MoveFront * 10` 映射，原因见下：
 *
 *        旧工程 ControlTask.c 的 HostEn 分支做的是 `SpeedY = MoveFront * 10`，
 *        而 MoveFront 是 0~255，算出来 0~2550 再钳到 1000。
 *        结果是 **MoveFront ≥ 100 就已经满速**，0~39% 的摇杆行程被压缩成满量程，
 *        响应曲线严重非线性。
 *
 *        本工程直接用 `MiniPC_GetCtrl()` 的成品值 —— 设备层已经做完了
 *        "0~255 → ±1000 线性映射 + 一阶低通 + 死区"，所以这里只做限幅，
 *        摇杆行程和推力是线性关系。
 *
 * @note  失联（linked = 0）时设备层已经把 8 个运动量清零，这里再整体撤掉
 *        RovStart 做二次保险，避免推进器拿着最后一帧指令一直跑。
 */
static void Control_FromHost(const MiniPC_Ctrl_t *hc, RovControl_t *ctrl)
{
    ctrl->Mode &= (uint16_t)~(RovStart | YawControl | DeepinControl | PitchRollControl);

    /* 链路在线才允许解锁 */
    if (hc->linked == 0U)
    {
        ctrl->SpeedX = ctrl->SpeedY = ctrl->SpeedZ = ctrl->SpeedYaw = 0;
        ctrl->PositionZ = Control_ClampDepth(ctrl->PositionZ);
        ctrl->AngleYaw = Attitude_Info.yaw_deg;
        return;
    }

    ctrl->Mode |= (uint16_t)RovStart;

    /* 四个轴向量已经是 ±1000 的成品值，直接限幅即可 */
    ctrl->SpeedX = Control_Clamp(hc->strafe);     /* 平移：正 = 右 */
    ctrl->SpeedY = Control_Clamp(hc->forward);    /* 前后：正 = 前进 */
    ctrl->SpeedZ = Control_Clamp(hc->vertical);   /* 垂向：正 = 上升 */

    /* B9 Bit0 = 定深姿态使能 */
    if (hc->depth_hold != 0U)
    {
        ctrl->Mode |= (uint16_t)(DeepinControl | PitchRollControl);
    }

    /* B9 Bit1 = 自稳（航向保持） */
    if (hc->stabilize != 0U)
    {
        ctrl->Mode |= (uint16_t)YawControl;
    }

    /* 有水平运动量时才锁航向，否则直接用偏航速度。
       旧工程是"只要有水平运动就置 YawControl"，这样在只推摇杆不转向时
       航向会被保持住（符合预期）；转向指令则走 SpeedYaw。
       注意 YawControl 优先级高于 SpeedYaw：两者同时存在时以航向保持为准。 */
    if ((hc->forward != 0) || (hc->strafe != 0))
    {
        ctrl->Mode |= (uint16_t)YawControl;
    }

    if ((ctrl->Mode & YawControl) != 0U)
    {
        /* 航向保持：目标追当前值 + 偏航速度增量 */
        ctrl->AngleYaw = Attitude_Info.yaw_deg + ((float)hc->yawrate * 0.1f);
        while (ctrl->AngleYaw >  180.0f) { ctrl->AngleYaw -= 360.0f; }
        while (ctrl->AngleYaw <= -180.0f) { ctrl->AngleYaw += 360.0f; }
        ctrl->SpeedYaw = 0;
    }
    else
    {
        ctrl->AngleYaw = Attitude_Info.yaw_deg;
        ctrl->SpeedYaw = Control_Clamp(hc->yawrate);
    }

    /* 垂向：定深时上位机给的是深度增量，否则是垂向速度 */
    if ((ctrl->Mode & DeepinControl) != 0U)
    {
        ctrl->PositionZ = Control_ClampDepth(ctrl->PositionZ - ((float)hc->vertical * 0.001f));
        ctrl->SpeedZ    = 0;
    }
    else
    {
        ctrl->PositionZ = Control_ClampDepth(ctrl->PositionZ);
    }

    ctrl->AnglePitch = 0.0f;
    ctrl->AngleRoll  = 0.0f;

    /* 灯光：0xC1 的 B10（0~255）折算成 0~100 百分比 */
    ctrl->Led0 = ctrl->Led1 = (uint8_t)(((uint32_t)hc->light * 100U) / 255U);
}

/* ========================== 任务入口 ========================== */

void ControlTask_Function(void *argument)
{
    (void)argument;

    uint32_t tick = osKernelGetTickCount();
    RovControl_t     ctrl  = {0};
    SbusMsg_t        sbus  = {0};
    AnoRemoteMsg_t   ano   = {0};
    const MiniPC_Ctrl_t *hc = MiniPC_GetCtrl();
    uint8_t          src;

    for (;;)
    {
        /* ---- 1. 依次 peek 各路输入（任一路无数据都要能继续运行） ---- */
        (void)xQueuePeek(SbusMessageQueueHandle,  &sbus, 0);
        (void)xQueuePeek(AnoRemoteRxQueueHandle,  &ano,  0);

        /* ---- 2. 源仲裁：SBUS > ANO > 上位机 ---- */
        if (sbus.Connect != 0U)
        {
            src = (uint8_t)Control_Src_Sbus;
        }
        else if (ano.Connect != 0U)
        {
            src = (uint8_t)Control_Src_Ano;
        }
        else if (hc->linked != 0U)
        {
            src = (uint8_t)Control_Src_Host;
        }
        else
        {
            src = (uint8_t)Control_Src_None;
        }

        /* ---- 3. 按源映射 ---- */
        switch (src)
        {
            case Control_Src_Sbus:
                Control_FromSbus(&sbus, &ctrl);
                break;

            case Control_Src_Ano:
                Control_FromAno(&ano, &ctrl);
                break;

            case Control_Src_Host:
                Control_FromHost(hc, &ctrl);
                break;

            case Control_Src_None:
            default:
                /* 全部离线：清零并撤掉解锁位，推进器不会拿着最后一帧指令继续跑 */
                ctrl.Mode    = 0U;
                ctrl.SpeedX  = 0;
                ctrl.SpeedY  = 0;
                ctrl.SpeedZ  = 0;
                ctrl.SpeedYaw= 0;
                ctrl.AngleYaw = Attitude_Info.yaw_deg;
                ctrl.AnglePitch = 0.0f;
                ctrl.AngleRoll  = 0.0f;
                break;
        }

        /* ---- 4. 发布 ---- */
        (void)xQueueOverwrite(RovControlQueueHandle, &ctrl);

        tick += PERIOD_CONTROL_MS;
        osDelayUntil(tick);
    }
}
