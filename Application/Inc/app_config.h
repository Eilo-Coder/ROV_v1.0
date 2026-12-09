/**
  * @file    app_config.h
  * @brief   应用层配置：任务周期、限幅、功能开关。
  * @note    换机型时优先改这里 + BSP/Inc/bsp_gpio.h，不要去动 CubeMX 生成文件。
  */
#ifndef APP_CONFIG_H
#define APP_CONFIG_H

/* ---------------- 任务周期（ms），必须与实际 osDelayUntil 一致 ---------------- */
#define PERIOD_IMU_MS            2U
#define PERIOD_PRESSURE_MS       20U
#define PERIOD_MOVE_MS           5U
#define PERIOD_CONTROL_MS        10U
#define PERIOD_REMOTE_MS         10U
#define PERIOD_HOST_MS           50U
#define PERIOD_SERVO_MS          20U
#define PERIOD_LED_MS            25U     /* 状态灯闪烁时间片，必须整除下面所有 LED_*_MS */
#define PERIOD_LEDOUT_MS         10U
#define PERIOD_ANO_MS            1U
#define PERIOD_NET_MS            5U

/* ---------------- 控制限幅 ---------------- */
#define CMD_SPEED_LIMIT          1000
#define SERVO_CMD_LIMIT          1000

/* ---------------- 定深保护（防止贴水面/触底持续顶推力） ---------------- */
#define DEPTH_MIN_TARGET         0.5f
#define DEPTH_MAX_TARGET         8.0f

/* ============================ 推进器 / DShot ============================ */

/* ---------------- DShot 速率与电调预热 ---------------- */

/**
 * DShot 速率，必须与电调固件配置一致。不确定就先试 300（兼容性最好）。
 * ⚠️ 600 在本板无法精确产生（TIM3 只有 84 MHz），驱动会自动降到 300
 *    并把 BSP_DShot_RateDowngraded 置 1 —— 烧录后请确认这个标志。
 */
#define DSHOT_RATE               300U

/**
 * 电调上电预热时长（ms）。这段期间只发"零油门"帧，不做任何闭环。
 * 电调上电后需要连续收到一段零油门帧才会解锁，否则后续指令会被忽略。
 * 旧工程用的是 osDelay(4000)，这里保持一致。预热期间 MoveTaskFunction 照常空转，
 * 不会阻塞其它任务。
 */
#define DSHOT_ARM_TIME_MS        4000U

/* ---------------- 推进器开环安全限制 ---------------- */

/**
 * 推进器输出总上限（0~1）。首次上电调试时建议先设成 0.2~0.3，
 * 确认方向和量程都对之后再放到 1.0。
 * ⚠️ 这个值直接乘在最终 DShot 推力上，是最有效的"限速保险"。
 */
#define THRUSTER_OUTPUT_SCALE    0.30f

/**
 * 电压补偿区间（V）。区间内按当前电压放大推力，补偿电池放电造成的推力下降。
 * 系数来自旧工程实测标定（18~26 V），换电池节数或推进器前必须复核。
 */
#define VOLT_COMP_MIN_V          18.0f
#define VOLT_COMP_MAX_V          26.0f
#define VOLT_COMP_GAIN           0.7f

/**
 * 近水面抑制：深度小于此值时按比例衰减 Pitch / Roll 输出，
 * 减少接近水面时推力与吸气的耦合振荡。设为 0 关闭。
 */
#define NEAR_SURFACE_DEPTH       10.0f

/* ============================ 四轴 PID 参数 ============================ */
/*
 * ⚠️⚠️ 这些值**照搬自旧工程 config/WBROV_XE/config.h**，但有三个前提已经变了，
 *      所以**不能直接认为它们在新板上可用**，必须重新整定：
 *
 *   1. 旧工程的 IMU 角度来自闭源 AHRS 库（libahrs.a），**无法确认它返回弧度还是度**。
 *      本工程统一用**角度制**（Attitude_Info.*_deg）。如果旧库返回的是弧度，
 *      那么这些 Kp/Kd 相当于在"误差小 57.3 倍"的前提下整定的，搬到角度制后会**偏强 57 倍**，
 *      表现为剧烈振荡。**所以首次上电必须把 THRUSTER_OUTPUT_SCALE 调小，并从很小的 Kp 起步。**
 *   2. 旧工程的 PID_Calc() 和本工程的 PID_Calculate() 积分语义不同
 *      （旧的是 Iout += Ki*e 并限幅 Iout；新的是 Integral += e 并限幅 Integral，
 *       再 Iout = Ki * Integral）。为此下方 PID_*_LIMIT_INTEGRAL 已按
 *       "旧 max_iout / Ki" 换算，保证积分饱和点一致。
 *   3. 旧工程周期 5 ms，本工程 PERIOD_MOVE_MS 也是 5 ms，这一点一致。
 *
 * 整定顺序建议：先 Kp（从小到大到刚好不振荡）→ 再 Kd（压振荡）→ 最后 Ki（消静差）。
 */

/* ---- 深度环（普通 PID，作为模糊 PID 的对照基准） ---- */
#define PID_DEPTH_KP             20.0f
#define PID_DEPTH_KI             0.0f
#define PID_DEPTH_KD             100.0f
#define PID_DEPTH_LIMIT_OUT      400.0f
/* 旧工程 max_iout = 100，Ki = 0 时积分恒为 0，这里给一个安全上限即可 */
#define PID_DEPTH_LIMIT_INTEGRAL 5000.0f

/* ---- 深度环（模糊 PID，由 Mode 位 FuzzyDepth 使能） ----
 * 基础增益沿用普通 PID；ScaleKx 是模糊推理对对应增益的最大修正量。
 * 量化区间按本工程定深范围 0.5~8.0 m 标定：
 *   ERange  = 2.0 m   —— 偏差超过 2 m 即满量程，覆盖起步最大 7.5 m 的收敛段
 *   EcRange = 0.5 m/s —— 误差变化率超过 0.5 m/s 即满量程
 * 上板后若发现下潜过猛或过于迟钝，优先调 ScaleKp / ScaleKd，再调 ERange。
 */
#define FZ_DEPTH_BASE_KP         20.0f
#define FZ_DEPTH_BASE_KI         0.0f
#define FZ_DEPTH_BASE_KD         100.0f
#define FZ_DEPTH_SCALE_KP        8.0f     /* Kp 修正量 ±8  → 生效范围 12~28 */
#define FZ_DEPTH_SCALE_KI        0.5f     /* Ki 修正量 ±0.5 */
#define FZ_DEPTH_SCALE_KD        40.0f    /* Kd 修正量 ±40 → 生效范围 60~140 */
#define FZ_DEPTH_KP_MIN          5.0f
#define FZ_DEPTH_KP_MAX          40.0f
#define FZ_DEPTH_KI_MIN         -2.0f
#define FZ_DEPTH_KI_MAX          2.0f
#define FZ_DEPTH_KD_MIN          10.0f
#define FZ_DEPTH_KD_MAX          200.0f
#define FZ_DEPTH_ERANGE          2.0f     /* ±2 m */
#define FZ_DEPTH_ECRANGE         0.5f     /* ±0.5 m/s */
#define FZ_DEPTH_DALPHA          0.85f    /* 微分低通，与普通 PID 一致 */

/* ---- 俯仰环 ---- */
#define PID_PITCH_KP             45.0f
#define PID_PITCH_KI             0.02f
#define PID_PITCH_KD             3000.0f
#define PID_PITCH_LIMIT_OUT      500.0f
/* 旧工程 max_iout=100, Ki=0.02 -> 100/0.02 = 5000 */
#define PID_PITCH_LIMIT_INTEGRAL 5000.0f

/* ---- 横滚环 ---- */
#define PID_ROLL_KP              40.0f
#define PID_ROLL_KI              0.02f
#define PID_ROLL_KD              3000.0f
#define PID_ROLL_LIMIT_OUT       500.0f
#define PID_ROLL_LIMIT_INTEGRAL  5000.0f

/* ---- 航向环 ---- */
#define PID_YAW_KP               12.0f
#define PID_YAW_KI               0.02f
#define PID_YAW_KD               1000.0f
#define PID_YAW_LIMIT_OUT        500.0f
#define PID_YAW_LIMIT_INTEGRAL   5000.0f

/**
 * PID 微分项一阶低通系数（0 = 关闭滤波，与旧工程行为完全一致）。
 * 旧工程没有微分滤波，而它的 Kd 高达 3000，在陀螺仪有噪声时微分项会放大抖动。
 * 本工程陀螺仪已经过 20 Hz 低通（IMU_GYRO_LPF_ALPHA），必要时可开启这层滤波。
 * 取 0.7 对应 fc ≈ 48 Hz（5 ms 周期）。0 < Alpha < 1 时生效。
 */
#define PID_D_LPF_ALPHA          0.0f

/** PID 死区（误差绝对值小于此值时停止计算）。0 = 关闭，与旧工程一致。 */
#define PID_DEADBAND             0.0f

/** 姿态反馈低通系数（新 LPF 语义：Alpha = 上一拍输出权重，越大越平滑）。 */
#define POSE_FDB_LPF_ALPHA       0.2f

/** 深度反馈低通系数。 */
#define DEPTH_FDB_LPF_ALPHA      0.5f

/* ---------------- 状态灯：闪烁节奏（单位 ms） ---------------- */
/* 闪烁是"短脉冲 + 长间隔"而不是方波：频率低、占空比小，看起来像心跳而不是频闪。
   所有值都必须能被 PERIOD_LED_MS 整除，且 (亮 + 灭) × 次数 不能超过一帧，
   否则 led_task.c 里的 _Static_assert 会直接报错。

   想整体放慢 → 调大 LED_FRAME_MS；想调单个脉冲 → 改对应 *_ON_MS / *_GAP_MS。 */
#define LED_FRAME_MS             2000U   /* 一帧时长 */

#define LED_PULSE_1_ON_MS        400U    /* 1 闪：亮 400 ms */
#define LED_PULSE_1_GAP_MS       1600U   /*       灭 1600 ms */

#define LED_PULSE_2_ON_MS        200U    /* 2 闪：亮 200 ms */
#define LED_PULSE_2_GAP_MS       600U    /*       灭 600 ms，共 2 次 */

#define LED_PULSE_4_ON_MS        150U    /* 4 闪：亮 150 ms */
#define LED_PULSE_4_GAP_MS       350U    /*       灭 350 ms，共 4 次 */

/* ---------------- 状态灯：电池电压阈值（单位 V） ---------------- */
/* 6S 锂电：满电 25.2 V，标称 22.2 V。原工程 MoveTask 的电压补偿区间是 18~26 V，
   这里取 20 V 告警、18 V 严重，与补偿区间下限对齐。 */
#define LED_BAT_LOW_V            20.0f   /* 低于此值：电池灯 2 闪（欠压） */
#define LED_BAT_CRIT_V           18.0f   /* 低于此值：电池灯 4 闪（严重欠压） */
/* 低于此值说明 ADC 通道没读到有效电压（未接电池 / 分压异常），
   此时电池灯熄灭而不是狂闪，避免误报欠压。 */
#define LED_BAT_SENSE_MIN_V      6.0f

/* ---------------- IMU：陀螺仪零偏校准 ---------------- */
/* 开机自动校准，取代原驱动里写死的三个预设零偏值（那是原工程某一块板子在某个温度下
   量出来的，换板子或温漂后就不准——这是零漂严重的主要来源）。

   做法：采 IMU_CALI_SAMPLES 个样本求均值，同时用峰峰值判断机器是否静止，
   只有静止时采到的才是真正的零偏；机器在动就丢弃本次结果、延时后重试。 */
#define IMU_CALI_SAMPLES         1000U   /* 每次校准采集的样本数（约 1 秒）        */
#define IMU_CALI_RETRY_DELAY_MS  200U    /* 判定"机器在动"后隔多久重试            */
#define IMU_CALI_MAX_RETRY       10U     /* 最大重试次数；0 = 一直重试直到成功     */
/* 静止判定阈值（陀螺仪原始 LSB 的峰峰值）。±2000 dps 量程下 1 LSB ≈ 0.061 dps。

   ⚠️ 这个值**必须明显大于传感器自身的噪声峰峰值**，否则静止时也会被误判成"在动"、
   一直重试到失败。2026-12-05 实测（230 Hz 带宽、机器静止）：
     静止噪声峰峰值 = 46 ~ 48 LSB，标准差 ≈ 9.5 LSB
   而当时阈值是 50 LSB —— **正好贴在噪声上，校准成功纯属运气**。

   现按 3 倍噪声峰峰值取 150 LSB（约 9 dps）：
     - 静止（含噪声）远低于阈值 → 不会误判
     - 手持晃动 / 水面摇晃会明显超过 → 仍能正确拒绝 */
#define IMU_CALI_STILL_THRESHOLD 150

/* ---------------- IMU：陀螺仪低通滤波 ---------------- */
/* 一阶低通，作用在**已减零偏**的角速度上（°/s）。

   为什么需要：BMI088 内部数字滤波器只能压到几十 Hz（当前配 47 Hz 档），
   任务 2 ms 采一次（500 Hz）仍会把带宽内的噪声全部采进来。
   2026-12-05 实测静止噪声标准差约 0.57 deg/s，直接积分会让角度在几秒内抖出可见误差。

   ⚠️ **Alpha 的含义**：`LPF.c` 的公式是
         Output = Alpha * Output_prev + (1 - Alpha) * Input
     所以 Alpha 是**上一拍输出的权重**，不是新输入的权重。
     换算关系（dt = 采样周期 0.002 s）：
         RC    = 1 / (2*pi*fc)
         Alpha = RC / (RC + dt)
     典型值对照（仿真验证，理论抑制比 = sqrt((1+Alpha)/(1-Alpha))）：
       Alpha = 0.20 → fc = 318 Hz，抑制 1.22x  （几乎不滤波，别用）
       Alpha = 0.50 → fc =  80 Hz，抑制 1.73x
       Alpha = 0.80 → fc =  20 Hz，抑制 2.98x  ← 现在
       Alpha = 0.90 → fc =   9 Hz，抑制 4.31x

   取 0.80 的代价：相位滞后约 8 ms、阶跃到 95% 约 28 ms。
   对 ROV 定深/定姿这种慢变信号完全无感；要做快速姿态机动就调小（0.5~0.6）。
   设为 0 等于关闭滤波（输出恒等于输入）。 */
#define IMU_GYRO_LPF_ALPHA       0.8f

/* ---------------- IMU：加速度计低通滤波 ---------------- */
/* 与陀螺仪同理（Alpha 语义见上方 `IMU_GYRO_LPF_ALPHA` 注释）。
   加速度计是 roll / pitch 的唯一长期参考，方向直接决定姿态角，所以它的噪声比陀螺仪更致命：
   陀螺仪噪声只影响积分（会被加速度计慢慢拉回），加速度计噪声直接进 atan2。

   硬件带宽已从 1600 Hz 降到 50 Hz（`Bmi088.c` 配置表，理论降噪 5.7 倍），
   这里再加一层软件低通压残留噪声。0.8 对应 fc ≈ 20 Hz，与陀螺仪保持一致，
   这样两个传感器的时间特性对齐，互补滤波的相位关系不会被破坏。

   ⚠️ 若要做撞击 / 振动检测，调小此值（0.5 → fc 80 Hz）。 */
#define IMU_ACCEL_LPF_ALPHA      0.8f

/* ---------------- IMU：姿态解算（互补滤波） ---------------- */
/* 陀螺仪只给角速度，要得到"转了多少度"必须积分；纯积分会漂，
   所以用加速度计的重力方向修正 roll / pitch（详见 Attitude.h）。 */

/* 互补滤波系数：每拍把陀螺积分结果往加速度计参考角拉回的比例。
   时间常数 ≈ dt / alpha。当前 dt = 2 ms、alpha = 0.02 → 约 0.1 s。
     alpha 越大 → 越信加速度计：修正快、抗漂强，但怕振动、动态时容易被带偏
     alpha 越小 → 越信陀螺仪：响应快、不怕振动，但零漂修正慢
   0.02 是水面机器人这类慢变场景的常用值；要抗剧烈振动可降到 0.005~0.01。 */
#define ATT_CF_ALPHA              0.02f

/* 加速度模长与 1g 的最大允许偏差（m/s²）。超出说明此刻不是"静止受重力"，
   而是在加速 / 撞击 / 剧烈晃动，此时用加速度计修正会把姿态拉歪，本帧直接跳过修正。
   1.5 m/s² ≈ 0.15 g，给一点噪声余量又不至于把明显运动放进来。 */
#define ATT_ACC_NORM_TOLERANCE    1.5f

/* ---------------- IMU：yaw 抗漂（在线零偏跟踪 + 静止冻结） ---------------- */
/* 互补滤波里 roll / pitch 有加速度计兜底，**yaw 只能纯积分**，是全系统漂得最快的量。
   2026-12-05 实测（板子静止 200 帧）：
     Z 轴残余零偏 +0.023 °/s  →  30 s 漂 0.54°，外推 10 分钟 14°、1 小时 83°
     Z 轴噪声标准差 0.045 °/s  →  随机游走，量级小得多，不是主因

   根因不是"开机校准没采够"：1000 样本的统计误差只有 0.045/√1000 = 0.0014 °/s，
   比实测残余小一个数量级 —— 说明是**零偏本身在开机后还在随温度缓慢变化**。
   开机只校准一次，之后温度一变就失配，所以必须在线跟踪。 */

/* 静止判定阈值（°/s）：三轴角速度（已减当前零偏估计）都要低于此值。
   ⚠️ 取值是"噪声"和"真实转动"之间的取舍：
     实测静止噪声标准差 0.045 °/s、峰峰值约 0.25 °/s → 阈值必须明显大于它，否则永远判不出静止
     2026-12-05 取 0.5 °/s（约 2 倍噪声峰峰值）
   代价：慢于 0.5 °/s 的真实转动会被误判成静止（yaw 被冻结、零偏被污染）。
   ROV 水下缓慢转向通常快于这个值；要跟踪极慢速转向可降到 0.3。 */
#define ATT_STILL_GYRO_DPS        0.5f

/* 连续多少帧静止才确认（防抖）。250 帧 × 2 ms = 0.5 s。
   太短 → 短暂的"恰好没动"就会被当成静止；
   太长 → 静止判定迟迟不生效，零偏跟踪启动慢。 */
#define ATT_STILL_CONFIRM_FRAMES  250U

/* 在线零偏跟踪速率：一阶滤波把"静止时的陀螺读数"缓慢并入零偏估计。
   时间常数 ≈ dt / alpha = 0.002 / 0.002 = 1 s。
   ⚠️ 必须慢：太快会把噪声当成零偏吸收掉，反而引入新的漂移；
   1 s 足够跟上温漂（分钟级），又不会吃掉真实的缓慢转动。 */
#define ATT_BIAS_TRACK_ALPHA      0.002f

/* 静止时是否冻结 yaw 积分。1 = 确认静止后 yaw 不再累加。
   这是"零偏跟踪"之外的第二道保险：即使零偏估计还有残差，静止时也不会继续累积。
   设 0 可关闭（只靠零偏跟踪）。 */
#define ATT_YAW_FREEZE_WHEN_STILL 1

#endif /* APP_CONFIG_H */
