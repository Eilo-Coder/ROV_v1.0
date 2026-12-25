/**
 * @file    move_task.c
 * @brief   四轴 PID 闭环 + 八推进器混控 + DShot 输出
 * @note    入口函数 MoveTaskFunction 由 CubeMX 在 MX_FREERTOS_Init() 中以 osThreadNew 创建，
 *          函数名必须与 .ioc 的 Entry Function 逐字一致（As external 约定）。
 *          队列由 CubeMX 统一创建，本任务只使用句柄，严禁再次 osMessageQueueNew。
 *
 * @details
 *          ┌──────────────── 每拍（5 ms）做的事 ────────────────
 *            1. peek 三路输入：控制命令 / IMU 姿态 / 深度
 *            2. 电调预热门禁：没预热完就只发零油门帧，不做闭环
 *            3. 安全检查：IMU 未就绪 / 未解锁 / 失联 / 定深但深度无效 → 全部清零
 *            4. 深度 / 俯仰 / 横滚 / 航向 四个 PID（按 Mode 位决定是否闭环）
 *            5. 电压补偿 + 近水面衰减
 *            6. 八推混控（WBROVTYPEXE 布局）
 *            7. 组内同比限幅 → BSP_DShot_WriteFloat() 发出
 *            8. 汇总状态投进 RovStatusQueueHandle
 *
 *          ┌──────────────── ⚠️ 两个必须知道的前提 ────────────────
 *          1. **姿态使用角度制**：姿态队列的弧度在本任务内转换成度，PID 参数按角度制标定。
 *             修改角度单位前必须重新整定，见 app_config.h 的 PID 段落说明。
 *          2. 定深数据异常时整机停机，恢复后须先回中。
 */
#include "move_task.h"
#include "move_safety.h"
#include "app_period.h"
#include "FreeRTOS.h"
#include "queue.h"      /* xQueuePeek / xQueueOverwrite：本文件用原生队列 API 读写邮箱 */

#include "app_config.h"
#include "app_queues.h"
#include "app_types.h"
#include "app_rov.h"
#include "bsp_dshot.h"
#include "bsp_adc.h"
#include "Attitude.h"
#include "PID.h"
#include "FuzzyPID.h"
#include "LPF.h"
#include <math.h>
#include <string.h>

/* ========================== 内部状态 ========================== */

/** 四个 PID 实例。做成全局是为了能在调试器里直接观察和在线改增益。 */
PID_Info_TypeDef Move_Pid_Depth;
PID_Info_TypeDef Move_Pid_Pitch;
PID_Info_TypeDef Move_Pid_Roll;
PID_Info_TypeDef Move_Pid_Yaw;

/** 深度环模糊 PID 实例（与上面的普通 PID 并存，由 Mode 位 FuzzyDepth 切换） */
FuzzyPID_t Move_FuzzyDepth;

/** 反馈低通滤波器（抑制传感器短时波动，避免微分项放大噪声）。 */
static LowPassFilter1p_Info_TypeDef s_lpf_pitch;
static LowPassFilter1p_Info_TypeDef s_lpf_roll;
static LowPassFilter1p_Info_TypeDef s_lpf_depth;

/** 电调预热起始时刻。 */
static uint32_t s_arm_start_tick;
static uint8_t  s_arm_state;

/** 上一次推送的状态快照（避免每拍整块重置）。 */
static RovStatus_t s_status;

/* ---- 调试镜像（全局，watch 用，不参与业务逻辑） ------------------------------
   电机不转时逐项看，能定位卡在哪个门禁：
     g_dbg_move_block       != 0 就是被门禁拦下；按位看是哪项（见 Move_Block_ 定义）
     g_dbg_move_mode        ctrl.Mode，重点看 RovStart 位有没有置上
     g_dbg_move_imu_status  App_RovGetStatus()，重点看 ImuInit 位
     g_dbg_move_axis[6]     六轴输出 [0]X [1]Y [2]Z [3]Pitch [4]Roll [5]Yaw
     g_dbg_move_prop[8]     八路最终推力（门禁通过才会非 0）
     g_dbg_move_arm         s_arm_state（1=预热中 2=就绪），预热没完也会拦
     g_dbg_move_ctrl_yx     ctrl.SpeedY / SpeedX（前后 / 平移指令） */
uint16_t g_dbg_move_block;
uint8_t  g_dbg_move_source;
uint16_t g_dbg_move_mode;
uint16_t g_dbg_move_imu_status;
float    g_dbg_move_axis[6];
float    g_dbg_target_yaw, g_dbg_target_depth;
float    g_dbg_volt_comp, g_dbg_surface_atten;
float    g_dbg_mix_scale[2]; /* 水平组、垂直组的限幅系数，未饱和为 1 */
uint32_t g_dbg_depth_updates;
int16_t  g_dbg_move_prop[BSP_DSHOT_MOTOR_COUNT];
uint8_t  g_dbg_move_arm;
int16_t  g_dbg_move_ctrl_y;
int16_t  g_dbg_move_ctrl_x;

/* 可选单次内存采样，调试器写 g_dbg_capture_axis = 2..5 启动。
   不打印、不等待外设，采满后自动冻结。 */
typedef struct
{
    uint32_t tick;
    uint16_t mode, block;
    float target, feedback, p, i, d, output;
    float axis, voltage;
    int16_t prop[8];
} MoveSample_t;

volatile uint8_t g_dbg_capture_axis;
volatile uint16_t g_dbg_capture_count;
#define MOVE_CAPTURE_SIZE 128U
volatile MoveSample_t g_dbg_capture_samples[MOVE_CAPTURE_SIZE];

static void Move_Record(uint32_t now)
{
    static uint8_t selected;
    uint8_t id = g_dbg_capture_axis;
    if (id < 2 || id > 5) { selected = 0; return; }
    if (id != selected) { selected = id; g_dbg_capture_count = 0; }
    uint16_t n = g_dbg_capture_count;
    if (n >= MOVE_CAPTURE_SIZE) { g_dbg_capture_axis = selected = 0; return; }
    const PID_Info_TypeDef *pid = id == 2 ? &Move_Pid_Depth : id == 3 ? &Move_Pid_Pitch :
                                  id == 4 ? &Move_Pid_Roll : &Move_Pid_Yaw;
    MoveSample_t sample = {
        .tick = now, .mode = g_dbg_move_mode, .block = g_dbg_move_block,
        .target = pid->Target, .feedback = pid->Measure,
        .p = pid->Pout, .i = pid->Iout, .d = pid->Dout, .output = pid->Output,
        .axis = g_dbg_move_axis[id], .voltage = s_status.Voltage
    };
    if (id == 2 && (sample.mode & FuzzyDepth) && !sample.block)
    {
        const FuzzyPID_Info_t *f = &Move_FuzzyDepth.Info;
        sample.feedback = s_lpf_depth.Output;
        sample.target = sample.feedback + f->Error;
        sample.p = f->Kp * f->Error;
        sample.i = f->Ki * f->Integral;
        sample.d = f->Kd * f->Derivative;
        sample.output = f->Output;
    }
    memcpy(sample.prop, g_dbg_move_prop, sizeof(sample.prop));
    g_dbg_capture_samples[n] = sample;
    ++n;
    g_dbg_capture_count = n;
    if (n == MOVE_CAPTURE_SIZE) g_dbg_capture_axis = selected = 0;
}

/* ========================== 内部函数 ========================== */

/* 压力帧以发布时刻区分，包括数值完全相同的连续新帧。 */
static uint32_t s_depth_stamp;
static bool s_depth_started;

/** @brief 初始化四个 PID（参数见 app_config.h）。 */
static void Move_InitPid(void)
{
    /* PID_Parameter 数组顺序：[KP, KI, KD, Alpha, Deadband, LimitIntegral, LimitOutput] */
    float depth_param[PID_PARAMETER_NUM] = {
        PID_DEPTH_KP, PID_DEPTH_KI, PID_DEPTH_KD,
        PID_D_LPF_ALPHA, PID_DEADBAND,
        PID_DEPTH_LIMIT_INTEGRAL, PID_DEPTH_LIMIT_OUT };
    float pitch_param[PID_PARAMETER_NUM] = {
        PID_PITCH_KP, PID_PITCH_KI, PID_PITCH_KD,
        PID_D_LPF_ALPHA, PID_DEADBAND,
        PID_PITCH_LIMIT_INTEGRAL, PID_PITCH_LIMIT_OUT };
    float roll_param[PID_PARAMETER_NUM] = {
        PID_ROLL_KP, PID_ROLL_KI, PID_ROLL_KD,
        PID_D_LPF_ALPHA, PID_DEADBAND,
        PID_ROLL_LIMIT_INTEGRAL, PID_ROLL_LIMIT_OUT };
    float yaw_param[PID_PARAMETER_NUM] = {
        PID_YAW_KP, PID_YAW_KI, PID_YAW_KD,
        PID_D_LPF_ALPHA, PID_DEADBAND,
        PID_YAW_LIMIT_INTEGRAL, PID_YAW_LIMIT_OUT };

    PID_Init(&Move_Pid_Depth, PID_POSITION, depth_param);
    PID_Init(&Move_Pid_Pitch, PID_POSITION, pitch_param);
    PID_Init(&Move_Pid_Roll,  PID_POSITION, roll_param);
    PID_Init(&Move_Pid_Yaw,   PID_POSITION, yaw_param);

    /* 模糊环使用秒制参数，按实际压力帧间隔更新。 */
    {
        FuzzyPID_Param_t fz;
        fz.BaseKp   = FZ_DEPTH_BASE_KP;  fz.BaseKi   = FZ_DEPTH_BASE_KI;  fz.BaseKd   = FZ_DEPTH_BASE_KD;
        fz.ScaleKp  = FZ_DEPTH_SCALE_KP; fz.ScaleKi  = FZ_DEPTH_SCALE_KI; fz.ScaleKd  = FZ_DEPTH_SCALE_KD;
        fz.KpMin    = FZ_DEPTH_KP_MIN;   fz.KpMax    = FZ_DEPTH_KP_MAX;
        fz.KiMin    = FZ_DEPTH_KI_MIN;   fz.KiMax    = FZ_DEPTH_KI_MAX;
        fz.KdMin    = FZ_DEPTH_KD_MIN;   fz.KdMax    = FZ_DEPTH_KD_MAX;
        fz.OutMin   = -PID_DEPTH_LIMIT_OUT; fz.OutMax = PID_DEPTH_LIMIT_OUT;
        fz.IntMin   = -PID_DEPTH_LIMIT_INTEGRAL; fz.IntMax = PID_DEPTH_LIMIT_INTEGRAL;
        fz.Deadband = PID_DEADBAND;
        fz.DAlpha   = FZ_DEPTH_DALPHA;
        fz.ERange   = FZ_DEPTH_ERANGE;
        fz.EcRange  = FZ_DEPTH_ECRANGE;
        fz.Dt       = (float)PERIOD_PRESSURE_MS / 1000.0f;
        FuzzyPID_Init(&Move_FuzzyDepth, &fz);
    }

    LowPassFilter1p_Init(&s_lpf_pitch, POSE_FDB_LPF_ALPHA);
    LowPassFilter1p_Init(&s_lpf_roll,  POSE_FDB_LPF_ALPHA);
    LowPassFilter1p_Init(&s_lpf_depth, DEPTH_FDB_LPF_ALPHA);
}

/* 模式变化只复位相关环。停机时复位全部。 */
static void Move_ResetLoops(uint16_t changed)
{
    if (changed & (DeepinControl | FuzzyDepth))
    {
        Move_Pid_Depth.PID_Calc_Clear(&Move_Pid_Depth);
        FuzzyPID_Reset(&Move_FuzzyDepth);
        s_depth_started = false;
    }
    if (changed & PitchRollControl)
    {
        Move_Pid_Pitch.PID_Calc_Clear(&Move_Pid_Pitch);
        Move_Pid_Roll.PID_Calc_Clear(&Move_Pid_Roll);
    }
    if (changed & YawControl) Move_Pid_Yaw.PID_Calc_Clear(&Move_Pid_Yaw);
}

static void Move_ClearPid(void)
{
    Move_ResetLoops(DeepinControl | PitchRollControl | YawControl);
}

/* 新样本到达或刚切入时更新。其余 5 ms 输出拍复用本次结果。 */
static float Move_Depth(const RovControl_t *ctrl, float raw, uint32_t stamp)
{
    const bool fuzzy = (ctrl->Mode & FuzzyDepth) != 0U;
    if (!s_depth_started || stamp != s_depth_stamp)
    {
        uint32_t ms = s_depth_started ? stamp - s_depth_stamp : PERIOD_PRESSURE_MS;
        if (!s_depth_started) s_lpf_depth.Initialized = false;
        s_depth_started = true;
        s_depth_stamp = stamp;
        g_dbg_depth_updates++;
        const float feedback = LowPassFilter1p_Update(&s_lpf_depth, raw);
        float target = ctrl->PositionZ;
        VAL_LIMIT(target, DEPTH_MIN_TARGET, DEPTH_MAX_TARGET);
        if (fuzzy)
        {
            Move_FuzzyDepth.Param.Dt = ms * 0.001f;
            return FuzzyPID_Calculate(&Move_FuzzyDepth, target, feedback);
        }
        return PID_CalculateSample(&Move_Pid_Depth, target, feedback, ms / PID_REFERENCE_MS, false);
    }
    return fuzzy ? Move_FuzzyDepth.Info.Output : Move_Pid_Depth.Output;
}

static float Move_VoltageFactor(float voltage)
{
    if (!(voltage > VOLT_COMP_MIN_V && voltage < VOLT_COMP_MAX_V)) return 1.0f;
    float ramp = fminf(1.0f, (voltage - VOLT_COMP_MIN_V) / VOLT_COMP_RAMP_V);
    return 1.0f + VOLT_COMP_GAIN * ramp * (VOLT_COMP_MAX_V - voltage) /
                  (VOLT_COMP_MAX_V - VOLT_COMP_MIN_V);
}

/**
 * @brief  八推进器混控（WBROVTYPEXE 布局）。
 * @param  axis 六轴输出：[0]X [1]Y [2]Z [3]Pitch [4]Roll [5]Yaw
 * @param  out  八路推力输出
 * @note   水平四推负责 X / Y / Yaw，垂直四推组合 Z / Pitch / Roll。
 *         ⚠️ 公式里的正负号**不是通用标准**，必须结合本板编号和推进器方向逐路验证。
 *         换接线优先改 bsp_dshot.h 的方向系数，不要动这里的符号。
 *
 *         MIX_SWAP_STRAFE_YAW=1 是对照实验：把横移杆接到原来的偏航差速、
 *         偏航杆接到原来的横移差速，用于确认推进器实际斜装方向。
 *         默认 0；对照版只能在断开推进器动力或可靠固定时验证方向。
 */
#ifndef MIX_SWAP_STRAFE_YAW
#define MIX_SWAP_STRAFE_YAW 0
#endif

static void Move_Mix(const float axis[6], float out[BSP_DSHOT_MOTOR_COUNT])
{
    const float y = axis[1], z = axis[2];
    const float pitch = axis[3], roll = axis[4];
#if MIX_SWAP_STRAFE_YAW
    const float x   = axis[5];
    const float yaw = axis[0];
#else
    const float x   = axis[0];
    const float yaw = axis[5];
#endif

    out[BSP_PROP_RIGHT_FRONT]        =  x - y - yaw;
    out[BSP_PROP_RIGHT_BACK]         = -x - y - yaw;
    out[BSP_PROP_LEFT_FRONT]         = -x - y + yaw;
    out[BSP_PROP_LEFT_BACK]          =  x - y + yaw;
    out[BSP_PROP_RIGHT_MIDDLE]       =  z - pitch + roll;
    out[BSP_PROP_LEFT_MIDDLE]        = -z + pitch + roll;
    out[BSP_PROP_EIGHT_RIGHT_MIDDLE] = -z - pitch - roll;
    out[BSP_PROP_EIGHT_LEFT_MIDDLE]  =  z + pitch - roll;
}

_Static_assert(THRUSTER_OUTPUT_LIMIT > 0 && THRUSTER_OUTPUT_LIMIT <= BSP_DSHOT_THRUST_LIMIT,
               "Invalid thruster limit");

static void Move_LimitGroup(float out[8], const uint8_t group[4], unsigned index)
{
    float peak = 0.0f;
    for (unsigned i = 0; i < 4; i++)
        peak = fmaxf(peak, fabsf(out[group[i]]));
    float scale = peak > THRUSTER_OUTPUT_LIMIT ? THRUSTER_OUTPUT_LIMIT / peak : 1.0f;
    g_dbg_mix_scale[index] = scale;
    for (unsigned i = 0; i < 4; i++)
        out[group[i]] *= scale;
}

static void Move_Output(const RovControl_t *ctrl, const float axis[6], int16_t applied[8])
{
    static const uint8_t horizontal[4] = {BSP_PROP_LEFT_FRONT, BSP_PROP_LEFT_BACK,
                                          BSP_PROP_RIGHT_FRONT, BSP_PROP_RIGHT_BACK};
    static const uint8_t vertical[4] = {BSP_PROP_LEFT_MIDDLE, BSP_PROP_RIGHT_MIDDLE,
                                        BSP_PROP_EIGHT_LEFT_MIDDLE, BSP_PROP_EIGHT_RIGHT_MIDDLE};
    float request[8];
    /* 同组中可能同时存在手动平移和航向 PID，必须在混控前分别定比例。 */
    const float manual = ctrl->Source == Control_Src_Host ?
                         HOST_MANUAL_OUTPUT_SCALE : THRUSTER_OUTPUT_SCALE;
    const float scaled[6] = {
        axis[0] * manual, axis[1] * manual,
        axis[2] * ((ctrl->Mode & DeepinControl) ? THRUSTER_OUTPUT_SCALE : manual),
        axis[3] * THRUSTER_OUTPUT_SCALE, axis[4] * THRUSTER_OUTPUT_SCALE,
        axis[5] * ((ctrl->Mode & YawControl) ? THRUSTER_OUTPUT_SCALE : manual)
    };
    Move_Mix(scaled, request);
    Move_LimitGroup(request, horizontal, 0);
    Move_LimitGroup(request, vertical, 1);
    BSP_DShot_WriteFloat(request, applied);
}

_Static_assert(PERIOD_DSHOT_MS > 0 && PERIOD_MOVE_MS % PERIOD_DSHOT_MS == 0,
               "DShot interval must divide control period");

/* 同一任务独占 DMA。超过本拍期限直接重算，不补发过时的推力。 */
static void Move_WaitRefresh(uint32_t *tick, const RovControl_t *ctrl, MoveGate_t *gate,
                             uint16_t block)
{
    const uint32_t start = *tick;
    for (;;)
    {
        App_WaitNext(tick, PERIOD_DSHOT_MS);
        uint32_t now = osKernelGetTickCount();
        if (now - start >= PERIOD_MOVE_MS)
        {
            *tick = now;
            return;
        }
        if (!block)
        {
            RovControl_t latest;
            if (!xQueuePeek(RovControlQueueHandle, &latest, 0) || latest.Source != ctrl->Source)
            {
                gate->neutral_seen = false;
                block = Move_Block_Neutral;
            }
            else
            {
                /* 刷新可以撤销许可，只有下一次完整计算才能重新放行。 */
                MoveGate_t check = *gate;
                uint16_t status = App_RovGetStatus();
                if (latest.Mode & DeepinControl)
                {
                    PressureMsg_t current;
                    if (!xQueuePeek(PressureMessageQueueHandle, &current, 0) || !Move_DepthInRange(&current))
                        status &= (uint16_t)~PressureInit;
                }
                block = Move_CheckSafety(&check, &latest, &g_rov_health, now, status, true);
                if (!check.neutral_seen) gate->neutral_seen = false;
                /* 模式切换时不沿用上一模式的垂推输出。 */
                if ((latest.Mode ^ ctrl->Mode) & DeepinControl) block |= Move_Block_NotStarted;
            }
        }
        if (block || g_dbg_dshot_fault) BSP_DShot_StopAll();
        else BSP_DShot_Refresh();
    }
}

/* ========================== 任务入口 ========================== */

void MoveTaskFunction(void *argument)
{
    (void)argument;

    uint32_t tick = osKernelGetTickCount();
    RovControl_t  ctrl  = {0};
    ImuMsg_t      imu   = {0};
    PressureMsg_t depth = {0};
    int16_t       propeller[BSP_DSHOT_MOTOR_COUNT] = {0};
    float         axis[6] = {0};
    float         voltage = 0.0f;
    float         volt_comp = 1.0f;
    float         surface_atten = 1.0f;
    uint16_t      block;
    uint16_t      imu_status;
    MoveGate_t    gate = {0};
    uint16_t      last_mode = 0U;

    memset(&s_status, 0, sizeof(s_status));

    /* ---- 初始化 DShot 与 PID ----
       BSP_DShot_Init() 只配置通道/DMA 并进入任务直发模式，不再启动 TIM13。
       预热期只发送零码，输出刷新与控制计算分频；
       预热结束（DSHOT_ARM_TIME_MS 后）在循环里自动切到 Ready 状态。 */
    BSP_DShot_Init((BSP_DShotRate_e)((DSHOT_RATE == 600U) ? BSP_DSHOT600
                                   : (DSHOT_RATE == 150U) ? BSP_DSHOT150
                                                           : BSP_DSHOT300));
    Move_InitPid();

    Move_ClearPid();                     /* 清掉可能累积的积分，防止上电自启动 */
    s_arm_state      = (uint8_t)Move_Arm_Warming;
    s_arm_start_tick = tick;

    for (;;)
    {
        if (!xQueuePeek(RovControlQueueHandle, &ctrl, 0))
            memset(&ctrl, 0, sizeof(ctrl));
        (void)xQueuePeek(ImuMessageQueueHandle,      &imu,   0);
        (void)xQueuePeek(PressureMessageQueueHandle, &depth, 0);

        imu_status = App_RovGetStatus();
        uint32_t now = osKernelGetTickCount();
        uint32_t elapsed = now - g_rov_health.move;
        if (elapsed >= CONTROL_STALE_MS)
        {
            s_arm_start_tick = now;
            s_arm_state = Move_Arm_Warming;
        }
        g_rov_health.move = now;
        if (now - s_arm_start_tick >= DSHOT_ARM_TIME_MS) { s_arm_state = Move_Arm_Ready; }
        if (!isfinite(imu.roll) || !isfinite(imu.pitch) || !isfinite(imu.yaw))
        {
            imu_status &= (uint16_t)~ImuInit;
            memset(&imu, 0, sizeof(imu));
        }
        if (!depth.connect_sta || !isfinite(depth.depth) ||
            now - g_rov_health.pressure >= PRESSURE_STALE_MS)
        {
            imu_status &= (uint16_t)~PressureInit;
            depth.depth = 0.0f;
            depth.temp = 0;
        }
        if ((ctrl.Mode & DeepinControl) && !Move_DepthInRange(&depth))
            imu_status &= (uint16_t)~PressureInit;
        block = Move_CheckSafety(&gate, &ctrl, &g_rov_health, now, imu_status,
                                 s_arm_state == Move_Arm_Ready);
        if (g_dbg_dshot_fault) { block |= Move_Block_OutputFault; }
        if (!(block & (Move_Block_NotArmed | Move_Block_ImuNotReady | Move_Block_OutputFault)))
        {
            imu_status |= RovInit;
        }

        /* ============ 3. 姿态反馈（角度制） ============
           ImuMsg_t 里是弧度（host_task 要上报所以保留弧度），
           本任务的 PID 参数按角度整定，这里统一转成度。 */
        const float fdb_roll_raw  = imu.roll  * 57.29577951f;
        const float fdb_pitch_raw = imu.pitch * 57.29577951f;
        const float fdb_yaw_raw   = imu.yaw   * 57.29577951f;

        const float fdb_pitch = LowPassFilter1p_Update(&s_lpf_pitch, fdb_pitch_raw);
        const float fdb_roll  = LowPassFilter1p_Update(&s_lpf_roll,  fdb_roll_raw);
        const float periods = (elapsed ? elapsed : PERIOD_MOVE_MS) / PID_REFERENCE_MS;

        voltage = BSP_ADC_GetBatteryVoltage();
        if (block) Move_ClearPid();
        else Move_ResetLoops(ctrl.Mode ^ last_mode);
        last_mode = block ? 0U : ctrl.Mode;
        volt_comp = 1.0f;
        surface_atten = 1.0f;
        if (block)
        {
            memset(axis, 0, sizeof(axis));
            memset(propeller, 0, sizeof(propeller));
            g_dbg_mix_scale[0] = g_dbg_mix_scale[1] = 0.0f;
            BSP_DShot_StopAll();
        }
        else
        {
            /* ============ 4. 四轴 PID ============ */

            axis[2] = (ctrl.Mode & DeepinControl) ?
                      Move_Depth(&ctrl, depth.depth, g_rov_health.pressure) : ctrl.SpeedZ;

            /* 贴水面或无可靠水深时抑制调平，不能把掉线解释成突然进入深水。 */
            if (NEAR_SURFACE_DEPTH > 0.0f)
            {
                bool valid = (imu_status & PressureInit) &&
                             now - g_rov_health.pressure < PRESSURE_STALE_MS;
                surface_atten = valid ?
                    fminf(1.0f, fmaxf(0.0f, depth.depth) / NEAR_SURFACE_DEPTH) : 0.0f;
            }

            /* ---- 俯仰 / 横滚：共用 PitchRollControl 模式位，各自独立闭环 ---- */
            if (surface_atten == 0.0f)
            {
                Move_ResetLoops(PitchRollControl);
                axis[3] = axis[4] = 0.0f;
            }
            else if ((ctrl.Mode & PitchRollControl) != 0U)
            {
                axis[3] = -PID_CalculateSample(&Move_Pid_Pitch, ctrl.AnglePitch, fdb_pitch, periods, false);
                axis[4] = -PID_CalculateSample(&Move_Pid_Roll, ctrl.AngleRoll, fdb_roll, periods, false);
            }
            else
            {
                axis[3] = ctrl.SpeedPitch;
                axis[4] = ctrl.SpeedRoll;
            }

            /* 误差和实际航向变化量分别折返，目标改变不造成 D 冲击。
               航向保持与手动偏航杆叠加，保证平移中也能转向。 */
            axis[5] = (ctrl.Mode & YawControl) ?
                      PID_CalculateSample(&Move_Pid_Yaw, ctrl.AngleYaw, fdb_yaw_raw, periods, true)
                          + (float)ctrl.SpeedYaw
                      : ctrl.SpeedYaw;

            axis[0] = ctrl.SpeedX;
            axis[1] = ctrl.SpeedY;

            /* ============ 5. 补偿 ============ */

            volt_comp = Move_VoltageFactor(voltage);
            for (uint8_t i = 0U; i < 6U; i++)
            {
                float v = (float)axis[i];

                v *= volt_comp;
                if ((i == 3U) || (i == 4U))   /* Pitch / Roll 额外受近水面抑制 */
                {
                    v *= surface_atten;
                }
                if (v >  (float)BSP_DSHOT_THRUST_LIMIT) { v =  (float)BSP_DSHOT_THRUST_LIMIT; }
                if (v < -(float)BSP_DSHOT_THRUST_LIMIT) { v = -(float)BSP_DSHOT_THRUST_LIMIT; }
                axis[i] = v;
            }

            Move_Output(&ctrl, axis, propeller);
            if (g_dbg_dshot_fault)
            {
                block |= Move_Block_OutputFault;
                memset(propeller, 0, sizeof(propeller));
            }
        }

        g_dbg_target_depth = ctrl.PositionZ;
        g_dbg_target_yaw = ctrl.AngleYaw;
        g_dbg_volt_comp = volt_comp;
        g_dbg_surface_atten = surface_atten;
        g_dbg_move_block      = block;
        g_dbg_move_source     = ctrl.Source;
        g_dbg_move_mode       = ctrl.Mode;
        g_dbg_move_imu_status = imu_status;
        g_dbg_move_arm        = s_arm_state;
        g_dbg_move_ctrl_y     = ctrl.SpeedY;
        g_dbg_move_ctrl_x     = ctrl.SpeedX;
        for (uint8_t i = 0U; i < 6U; i++) { g_dbg_move_axis[i] = axis[i]; }
        for (uint8_t i = 0U; i < BSP_DSHOT_MOTOR_COUNT; i++) { g_dbg_move_prop[i] = propeller[i]; }

        /* ============ 9. 状态汇总 ============ */
        s_status.Mode             = block ? (ctrl.Mode & ~RovStart) : ctrl.Mode;
        s_status.Status           = imu_status;
        s_status.SpeedX           = block ? 0.0f : (float)ctrl.SpeedX;
        s_status.SpeedY           = block ? 0.0f : (float)ctrl.SpeedY;
        s_status.SpeedZ           = block ? 0.0f : (float)ctrl.SpeedZ;
        s_status.PositionZ        = ctrl.PositionZ;
        s_status.AngleRoll        = fdb_roll_raw;
        s_status.AnglePitch       = fdb_pitch_raw;
        s_status.AngleYaw         = fdb_yaw_raw;
        s_status.Voltage          = voltage;
        s_status.ImuTemperature   = imu.temp;
        s_status.MS5837Temperature= (float)depth.temp * 0.01f;
        s_status.MS5837Depth      = depth.depth;

        /* 告警位：定深不可用 / 电调未就绪 都值得报上去 */
        s_status.Warning = 0U;
        if (!(imu_status & PressureInit) || now - g_rov_health.pressure >= PRESSURE_STALE_MS)
        {
            s_status.Warning |= (uint8_t)PressrueDisconnect;
        }
        if (block & Move_Block_ImuNotReady)
        {
            s_status.Warning |= (uint8_t)ImuIniting;
        }
        if (!block)
        {
            s_status.Warning |= (uint8_t)RovNormal;
        }

        Move_Record(now);
        (void)xQueueOverwrite(RovStatusQueueHandle, &s_status);

        Move_WaitRefresh(&tick, &ctrl, &gate, block);
    }
}
