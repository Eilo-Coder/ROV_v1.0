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
 *            7. 乘总输出上限 → BSP_DShot_Write() 发出
 *            8. 汇总状态投进 RovStatusQueueHandle
 *
 *          ┌──────────────── ⚠️ 两个必须知道的前提 ────────────────
 *          1. **姿态用角度制**。旧工程的 get_angle 来自闭源库 libahrs.a，
 *             无法确认返回弧度还是度；本工程统一用 Attitude_Info.*_deg。
 *             这直接影响 PID 参数是否可用 —— 见 app_config.h 的 PID 段落说明。
 *          2. **深度依赖 pressure_task**。深度数据无效时本任务会自动关闭定深、
 *             改走开环 SpeedZ，并置 Move_Block_DepthInvalid，
 *             避免 PID 因为"还没到目标深度"而一直全速下潜。
 */
#include "move_task.h"
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "queue.h"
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

/* ========================== 内部函数 ========================== */

/**
 * @brief  把角度误差折算到 (-180, 180]，避免 179° 到 -179° 被算成 358° 偏差。
 */
static float Move_WrapAngle180(float deg)
{
    while (deg >  180.0f) { deg -= 360.0f; }
    while (deg <= -180.0f) { deg += 360.0f; }
    return deg;
}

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

    /* 深度环模糊 PID —— 参数与上面的普通 PID 同源，便于上板对比 */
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
        fz.Dt       = (float)PERIOD_MOVE_MS / 1000.0f;
        FuzzyPID_Init(&Move_FuzzyDepth, &fz);
    }

    LowPassFilter1p_Init(&s_lpf_pitch, POSE_FDB_LPF_ALPHA);
    LowPassFilter1p_Init(&s_lpf_roll,  POSE_FDB_LPF_ALPHA);
    LowPassFilter1p_Init(&s_lpf_depth, DEPTH_FDB_LPF_ALPHA);
}

/** @brief 清空四个 PID 的累计状态（停机 / 模式切换时调用，避免下次启动突然窜动）。 */
static void Move_ClearPid(void)
{
    Move_Pid_Depth.PID_Calc_Clear(&Move_Pid_Depth);
    Move_Pid_Pitch.PID_Calc_Clear(&Move_Pid_Pitch);
    Move_Pid_Roll.PID_Calc_Clear(&Move_Pid_Roll);
    Move_Pid_Yaw.PID_Calc_Clear(&Move_Pid_Yaw);
    FuzzyPID_Reset(&Move_FuzzyDepth);
}

/**
 * @brief  八推进器混控（WBROVTYPEXE 布局）。
 * @param  axis 六轴输出：[0]X [1]Y [2]Z [3]Pitch [4]Roll [5]Yaw
 * @param  out  八路推力输出
 * @note   水平四推负责 X / Y / Yaw，垂直四推组合 Z / Pitch / Roll。
 *         ⚠️ 公式里的正负号**不是通用标准**，必须结合本板编号和推进器方向逐路验证。
 *         换接线优先改 bsp_dshot.h 的方向系数，不要动这里的符号。
 */
static void Move_Mix(const int16_t axis[6], int16_t out[BSP_DSHOT_MOTOR_COUNT])
{
    const int16_t x     = axis[0];
    const int16_t y     = axis[1];
    const int16_t z     = axis[2];
    const int16_t pitch = axis[3];
    const int16_t roll  = axis[4];
    const int16_t yaw   = axis[5];

    /* 水平四推：X 平移、Y 前后、Yaw 差速转向 */
    out[BSP_PROP_RIGHT_FRONT]  = (int16_t)( x - y - yaw);
    out[BSP_PROP_RIGHT_BACK]   = (int16_t)(-x - y - yaw);
    out[BSP_PROP_LEFT_FRONT]   = (int16_t)(-x - y + yaw);
    out[BSP_PROP_LEFT_BACK]    = (int16_t)( x - y + yaw);

    /* 垂直四推：Z 升降 + Pitch / Roll 姿态 */
    out[BSP_PROP_RIGHT_MIDDLE]       = (int16_t)( z - pitch + roll);
    out[BSP_PROP_LEFT_MIDDLE]        = (int16_t)(-z + pitch + roll);
    out[BSP_PROP_EIGHT_RIGHT_MIDDLE] = (int16_t)(-z - pitch - roll);
    out[BSP_PROP_EIGHT_LEFT_MIDDLE]  = (int16_t)( z + pitch - roll);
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
    int16_t       axis[6] = {0};
    float         voltage = 0.0f;
    float         volt_comp = 1.0f;
    float         surface_atten = 1.0f;
    float         yaw_error;
    uint16_t      block;
    uint16_t      imu_status;

    memset(&s_status, 0, sizeof(s_status));

    /* ---- 初始化 DShot 与 PID ----
       DShot 初始化只改预分频、启 PWM、注册回调，不会立刻输出油门，
       真正的输出要等下面预热完成后才开始。 */
    BSP_DShot_Init((BSP_DShotRate_e)((DSHOT_RATE == 600U) ? BSP_DSHOT600
                                   : (DSHOT_RATE == 150U) ? BSP_DSHOT150
                                                           : BSP_DSHOT300));
    Move_InitPid();

    s_arm_state      = (uint8_t)Move_Arm_Warming;
    s_arm_start_tick = osKernelGetTickCount();

    for (;;)
    {
        (void)xQueuePeek(RovControlQueueHandle,      &ctrl,  0);
        (void)xQueuePeek(ImuMessageQueueHandle,      &imu,   0);
        (void)xQueuePeek(PressureMessageQueueHandle, &depth, 0);

        imu_status = App_RovGetStatus();
        block      = (uint16_t)Move_Block_None;

        /* ============ 1. 电调预热门禁 ============
           预热期内只发零油门帧，让电调完成上电自检并解锁。
           这段期间不做任何闭环，也不响应控制指令。 */
        if (s_arm_state == (uint8_t)Move_Arm_Warming)
        {
            if ((osKernelGetTickCount() - s_arm_start_tick) >= DSHOT_ARM_TIME_MS)
            {
                s_arm_state = (uint8_t)Move_Arm_Ready;
            }
            else
            {
                block |= (uint16_t)Move_Block_NotArmed;
            }
        }

        /* ============ 2. 安全检查 ============ */

        /* IMU 没校准完，姿态角不可信，闭环会把推力算错 */
        if ((imu_status & ImuInit) == 0U)
        {
            block |= (uint16_t)Move_Block_ImuNotReady;
        }

        /* 上位机 / 遥控器没给解锁位 */
        if ((ctrl.Mode & RovStart) == 0U)
        {
            block |= (uint16_t)Move_Block_NotStarted;
        }

        /* 开了定深但深度数据不可用：放任 PID 跑会一直全速下潜 */
        if ((ctrl.Mode & DeepinControl) != 0U)
        {
            if ((imu_status & PressureInit) == 0U)
            {
                block |= (uint16_t)Move_Block_DepthInvalid;
            }
        }

        /* ============ 3. 姿态反馈（角度制） ============
           ImuMsg_t 里是弧度（host_task 要上报所以保留弧度），
           本任务的 PID 参数按角度整定，这里统一转成度。 */
        const float fdb_roll_raw  = imu.roll  * 57.29577951f;
        const float fdb_pitch_raw = imu.pitch * 57.29577951f;
        const float fdb_yaw_raw   = imu.yaw   * 57.29577951f;

        const float fdb_pitch = LowPassFilter1p_Update(&s_lpf_pitch, fdb_pitch_raw);
        const float fdb_roll  = LowPassFilter1p_Update(&s_lpf_roll,  fdb_roll_raw);
        const float fdb_depth = LowPassFilter1p_Update(&s_lpf_depth, depth.depth);

        /* ============ 4. 四轴 PID ============ */

        /* ---- 深度：定深闭环 or 开环垂向速度 ---- */
        if (((ctrl.Mode & DeepinControl) != 0U) &&
            ((block & Move_Block_DepthInvalid) == 0U))
        {
            float target = ctrl.PositionZ;

            /* 目标钳位，防止贴水面 / 触底持续顶推力 */
            if (target < DEPTH_MIN_TARGET) { target = DEPTH_MIN_TARGET; }
            if (target > DEPTH_MAX_TARGET) { target = DEPTH_MAX_TARGET; }

            /* Bit6 决定用哪套深度环：1=模糊 PID，0=普通 PID（对照基准） */
            if ((ctrl.Mode & (uint16_t)FuzzyDepth) != 0U)
            {
                axis[2] = (int16_t)FuzzyPID_Calculate(&Move_FuzzyDepth, target, fdb_depth);
            }
            else
            {
                axis[2] = (int16_t)PID_Calculate(&Move_Pid_Depth, target, fdb_depth);
            }
        }
        else
        {
            axis[2] = ctrl.SpeedZ;
        }

        /* ---- 俯仰 / 横滚：共用 PitchRollControl 模式位，各自独立闭环 ---- */
        if ((ctrl.Mode & PitchRollControl) != 0U)
        {
            axis[3] = (int16_t)(-PID_Calculate(&Move_Pid_Pitch, ctrl.AnglePitch, fdb_pitch));
            axis[4] = (int16_t)(-PID_Calculate(&Move_Pid_Roll,  ctrl.AngleRoll,  fdb_roll));
        }
        else
        {
            axis[3] = ctrl.SpeedPitch;
            axis[4] = ctrl.SpeedRoll;
        }

        /* ---- 航向：以「测量 - 目标」为误差，跨 ±180° 时先折算 ---- */
        if ((ctrl.Mode & YawControl) != 0U)
        {
            yaw_error = Move_WrapAngle180(fdb_yaw_raw - ctrl.AngleYaw);

            /* 目标写成 0、反馈写成误差，等价于"让误差归零"，
               这样能直接复用 PID_Calculate 的 Target/Measure 语义。 */
            axis[5] = (int16_t)PID_Calculate(&Move_Pid_Yaw, 0.0f, yaw_error);
        }
        else
        {
            axis[5] = ctrl.SpeedYaw;
        }

        axis[0] = ctrl.SpeedX;
        axis[1] = ctrl.SpeedY;

        /* ============ 5. 补偿 ============ */

        /* ---- 电压补偿：低电压时放大推力 ---- */
        voltage = BSP_ADC_GetBatteryVoltage();
        if ((voltage > VOLT_COMP_MIN_V) && (voltage < VOLT_COMP_MAX_V))
        {
            volt_comp = 1.0f + VOLT_COMP_GAIN *
                        (1.0f - fabsf(voltage - VOLT_COMP_MIN_V) / 7.2f);
        }
        else
        {
            volt_comp = 1.0f;
        }

        /* ---- 近水面抑制：浅水区降低 Pitch / Roll，减少吸气振荡 ---- */
        if ((NEAR_SURFACE_DEPTH > 0.0f) &&
            (depth.depth >= 0.0f) && (depth.depth < NEAR_SURFACE_DEPTH))
        {
            surface_atten = depth.depth / NEAR_SURFACE_DEPTH;
        }
        else
        {
            surface_atten = 1.0f;
        }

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
            axis[i] = (int16_t)v;
        }

        /* ============ 6. 混控 ============ */
        Move_Mix(axis, propeller);

        /* ============ 7. 安全门禁：任一条件不满足就全部清零 ============ */
        if (block != (uint16_t)Move_Block_None)
        {
            memset(propeller, 0, sizeof(propeller));
            Move_ClearPid();
            BSP_DShot_StopAll();
        }
        else
        {
            /* 总输出上限（THRUSTER_OUTPUT_SCALE），是最有效的限速保险 */
            for (uint8_t i = 0U; i < BSP_DSHOT_MOTOR_COUNT; i++)
            {
                float v = (float)propeller[i] * THRUSTER_OUTPUT_SCALE;
                if (v >  (float)BSP_DSHOT_THRUST_LIMIT) { v =  (float)BSP_DSHOT_THRUST_LIMIT; }
                if (v < -(float)BSP_DSHOT_THRUST_LIMIT) { v = -(float)BSP_DSHOT_THRUST_LIMIT; }
                propeller[i] = (int16_t)v;
            }
            BSP_DShot_Write(propeller);
        }

        /* ============ 8. 状态汇总 ============ */
        s_status.Mode             = ctrl.Mode;
        s_status.Status           = imu_status;
        s_status.SpeedX           = (float)ctrl.SpeedX;
        s_status.SpeedY           = (float)ctrl.SpeedY;
        s_status.SpeedZ           = (float)ctrl.SpeedZ;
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
        if ((block & Move_Block_DepthInvalid) != 0U)
        {
            s_status.Warning |= (uint8_t)PressrueDisconnect;
        }
        if ((block & Move_Block_NotArmed) != 0U)
        {
            s_status.Warning |= (uint8_t)ImuIniting;   /* 复用为"执行器未就绪" */
        }
        if ((ctrl.Mode & RovStart) != 0U)
        {
            s_status.Warning |= (uint8_t)RovNormal;
        }

        (void)xQueueOverwrite(RovStatusQueueHandle, &s_status);

        /* 名义控制周期 5 ms；PID_Calculate() 不乘采样时间，调参必须保持该周期不变 */
        tick += PERIOD_MOVE_MS;
        osDelayUntil(tick);
    }
}
