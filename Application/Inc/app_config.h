/**
 * @file    app_config.h
 * @brief   应用层参数配置：任务周期、控制限幅、PID 增益、状态灯节奏与 IMU 解算参数。
 * @note    所有可调参数集中在本文件；各任务周期常量必须与 osDelayUntil 的实际步长一致。
 */
#ifndef APP_CONFIG_H
#define APP_CONFIG_H

/* ============================ 任务周期（ms） ============================ */
/* osDelayUntil 以这些值为步长，决定各任务的调度频率。 */
#define PERIOD_IMU_MS            2U    /* IMU 采集与姿态解算周期 */
#define PERIOD_PRESSURE_MS       20U   /* 深度传感器采集周期 */
#define PERIOD_MOVE_MS           5U    /* 推力分配与 DShot 输出周期 */
#define PERIOD_CONTROL_MS        10U   /* 控制源仲裁周期 */
#define PERIOD_REMOTE_MS         10U   /* 遥控器数据接收周期 */
#define PERIOD_HOST_MS           50U   /* 上位机链路维护周期 */
#define PERIOD_SERVO_MS          20U   /* 舵机输出周期 */
#define PERIOD_LED_MS            25U   /* 状态灯时间片，必须整除下面所有 LED_*_MS */
#define PERIOD_LEDOUT_MS         10U   /* 船外灯输出周期 */
#define PERIOD_ANO_MS            1U    /* ANO 帧收发周期 */
#define PERIOD_NET_MS            5U    /* 网络数据发送周期 */

/* ============================ 控制限幅 ============================ */
#define CMD_SPEED_LIMIT          1000  /* 速度指令幅值上限，正负对称 */
#define SERVO_CMD_LIMIT          1000  /* 舵机指令幅值上限，正负对称 */

/* ============================ 定深保护 ============================ */
/* 目标深度被钳位在该区间内，防止持续顶推水面或压向池底。 */
#define DEPTH_MIN_TARGET         0.5f  /* 最小目标深度（m） */
#define DEPTH_MAX_TARGET         8.0f  /* 最大目标深度（m） */

/* ============================ 推进器 / DShot ============================ */

/**
 * DShot 速率档位，必须与电调配置一致；300 的兼容性最好。
 * 本板 TIM3 时钟为 84 MHz，无法精确产生 600，驱动会自动降到 300，
 * 并置位 BSP_DShot_RateDowngraded 供运行时确认。
 */
#define DSHOT_RATE               300U  /**< DShot 速率档位 */

/**
 * 电调上电预热时长（ms）。
 * 电调上电后需连续收到零油门帧才会解锁；预热期间只发零油门、不进入闭环，
 * 但推力分配任务照常运行，不阻塞其它任务。
 */
#define DSHOT_ARM_TIME_MS        4000U  /**< 电调预热时长（ms） */

/**
 * 推进器输出总缩放系数（0~1），直接乘在最终 DShot 推力上。
 * 这是最直接的推力保险：首次上电调试建议 0.2~0.3，
 * 确认方向和量程都正确后再逐步上调到 1.0。
 */
#define THRUSTER_OUTPUT_SCALE    0.30f  /**< 推进器总输出缩放系数 */

/**
 * 电池电压补偿区间（V）与增益。
 * 电压在区间内时按当前电压放大推力，补偿电池放电造成的推力下降；
 * 更换电池节数或推进器后必须重新标定这三个值。
 */
#define VOLT_COMP_MIN_V          18.0f  /* 补偿区间下限（V） */
#define VOLT_COMP_MAX_V          26.0f  /* 补偿区间上限（V） */
#define VOLT_COMP_GAIN           0.7f   /* 电压补偿增益 */

/**
 * 近水面抑制起始深度（m）。
 * 深度小于此值时按比例衰减 Pitch / Roll 输出，减少近水面推力与吸气的耦合振荡；
 * 设为 0 关闭该功能。
 */
#define NEAR_SURFACE_DEPTH       10.0f  /**< 近水面抑制起始深度（m） */

/* ============================ 四轴 PID 参数 ============================ */
/*
 * 角度反馈统一使用角度制（Attitude_Info.*_deg），输出限幅与混控输入量纲一致。
 * 首次上电请配合 THRUSTER_OUTPUT_SCALE 从小推力起步整定：
 *   Kp 由小到大至临界振荡 → Kd 抑制振荡 → Ki 消除静差。
 */

/* ---- 深度环（普通 PID） ---- */
#define PID_DEPTH_KP             20.0f   /* 比例增益 */
#define PID_DEPTH_KI             0.0f    /* 积分增益 */
#define PID_DEPTH_KD             100.0f  /* 微分增益 */
#define PID_DEPTH_LIMIT_OUT      400.0f  /* 输出限幅 */
#define PID_DEPTH_LIMIT_INTEGRAL 5000.0f /* 积分累积限幅，防止积分饱和 */

/* ---- 深度环（模糊 PID，由 Mode 位 FuzzyDepth 使能） ----
 * 基础增益与普通 PID 相同；ScaleKx 是模糊推理对对应增益的最大修正量。
 * 量化区间按定深范围 0.5~8.0 m 标定：
 *   ERange  = 2.0 m   —— 偏差超过 2 m 即满量程，覆盖起步最大 7.5 m 的收敛段
 *   EcRange = 0.5 m/s —— 误差变化率超过 0.5 m/s 即满量程
 * 下潜过猛或过于迟钝时优先调整 ScaleKp / ScaleKd，再调整 ERange。
 */
#define FZ_DEPTH_BASE_KP         20.0f   /* 基础比例增益 */
#define FZ_DEPTH_BASE_KI         0.0f    /* 基础积分增益 */
#define FZ_DEPTH_BASE_KD         100.0f  /* 基础微分增益 */
#define FZ_DEPTH_SCALE_KP        8.0f    /* Kp 修正量 ±8，生效范围 12~28 */
#define FZ_DEPTH_SCALE_KI        0.5f    /* Ki 修正量 ±0.5 */
#define FZ_DEPTH_SCALE_KD        40.0f   /* Kd 修正量 ±40，生效范围 60~140 */
#define FZ_DEPTH_KP_MIN          5.0f    /* 修正后 Kp 下限 */
#define FZ_DEPTH_KP_MAX          40.0f   /* 修正后 Kp 上限 */
#define FZ_DEPTH_KI_MIN         -2.0f    /* 修正后 Ki 下限 */
#define FZ_DEPTH_KI_MAX          2.0f    /* 修正后 Ki 上限 */
#define FZ_DEPTH_KD_MIN          10.0f   /* 修正后 Kd 下限 */
#define FZ_DEPTH_KD_MAX          200.0f  /* 修正后 Kd 上限 */
#define FZ_DEPTH_ERANGE          2.0f    /* 误差量化满量程（m） */
#define FZ_DEPTH_ECRANGE         0.5f    /* 误差变化率量化满量程（m/s） */
#define FZ_DEPTH_DALPHA          0.85f   /* 微分项一阶低通系数 */

/* ---- 俯仰环 ---- */
#define PID_PITCH_KP             45.0f   /* 比例增益 */
#define PID_PITCH_KI             0.02f   /* 积分增益 */
#define PID_PITCH_KD             3000.0f /* 微分增益 */
#define PID_PITCH_LIMIT_OUT      500.0f  /* 输出限幅 */
#define PID_PITCH_LIMIT_INTEGRAL 5000.0f /* 积分累积限幅 */

/* ---- 横滚环 ---- */
#define PID_ROLL_KP              40.0f   /* 比例增益 */
#define PID_ROLL_KI              0.02f   /* 积分增益 */
#define PID_ROLL_KD              3000.0f /* 微分增益 */
#define PID_ROLL_LIMIT_OUT       500.0f  /* 输出限幅 */
#define PID_ROLL_LIMIT_INTEGRAL  5000.0f /* 积分累积限幅 */

/* ---- 航向环 ---- */
#define PID_YAW_KP               12.0f   /* 比例增益 */
#define PID_YAW_KI               0.02f   /* 积分增益 */
#define PID_YAW_KD               1000.0f /* 微分增益 */
#define PID_YAW_LIMIT_OUT        500.0f  /* 输出限幅 */
#define PID_YAW_LIMIT_INTEGRAL   5000.0f /* 积分累积限幅 */

/**
 * PID 微分项一阶低通系数（0 = 关闭滤波）。
 * 陀螺仪已通过 IMU_GYRO_LPF_ALPHA 做低通，本层是可选的第二级滤波，
 * 用来进一步抑制高 Kd 对噪声的放大；取 0.7 对应 fc ≈ 48 Hz（5 ms 周期）。
 * 仅当 0 < Alpha < 1 时生效。
 */
#define PID_D_LPF_ALPHA          0.0f  /**< 微分项低通系数 */

/** PID 死区：误差绝对值小于此值时停止积分累积。0 = 关闭（度）。 */
#define PID_DEADBAND             0.0f  /**< PID 死区（度） */

/** 姿态反馈低通系数：Alpha 为上一拍输出权重，越大越平滑（见 LPF.c）。 */
#define POSE_FDB_LPF_ALPHA       0.2f  /**< 姿态反馈低通系数 */

/** 深度反馈低通系数：Alpha 为上一拍输出权重，越大越平滑。 */
#define DEPTH_FDB_LPF_ALPHA      0.5f  /**< 深度反馈低通系数 */

/* ============================ 状态灯：闪烁节奏（ms） ============================ */
/*
 * 闪烁采用「短脉冲 + 长间隔」而非方波：频率低、占空比小，观感接近心跳。
 * 所有值必须能被 PERIOD_LED_MS 整除，且 (亮 + 灭) × 次数 不能超过一帧，
 * 否则 led_task.c 中的静态断言会直接报错。
 * 整体放慢调大 LED_FRAME_MS；调整单个脉冲改对应 *_ON_MS / *_GAP_MS。
 */
#define LED_FRAME_MS             2000U  /* 一帧时长 */

#define LED_PULSE_1_ON_MS        400U   /* 1 闪：亮 400 ms */
#define LED_PULSE_1_GAP_MS       1600U  /* 1 闪：灭 1600 ms */

#define LED_PULSE_2_ON_MS        200U   /* 2 闪：每次亮 200 ms */
#define LED_PULSE_2_GAP_MS       600U   /* 2 闪：每次灭 600 ms */

#define LED_PULSE_4_ON_MS        150U   /* 4 闪：每次亮 150 ms */
#define LED_PULSE_4_GAP_MS       350U   /* 4 闪：每次灭 350 ms */

/* ============================ 状态灯：电池电压阈值（V） ============================ */
/* 6S 锂电满电 25.2 V、标称 22.2 V；20 V 告警、18 V 严重欠压，与电压补偿下限对齐。 */
#define LED_BAT_LOW_V            20.0f  /* 低于此值：电池灯 2 闪（欠压） */
#define LED_BAT_CRIT_V           18.0f  /* 低于此值：电池灯 4 闪（严重欠压） */
/** ADC 未读到有效电压（未接电池 / 分压异常）的判定值：低于此值时电池灯熄灭而非狂闪。 */
#define LED_BAT_SENSE_MIN_V      6.0f  /**< ADC 有效电压下限（V） */

/* ============================ IMU：陀螺仪零偏校准 ============================ */
/*
 * 开机自动校准零偏：采集 IMU_CALI_SAMPLES 个样本求均值，
 * 同时用峰峰值判断机器是否静止；只有静止时采到的才是有效零偏，
 * 机器在动则丢弃本次结果并延时重试。
 */
#define IMU_CALI_SAMPLES         1000U  /* 每次校准采集的样本数（约 1 s） */
#define IMU_CALI_RETRY_DELAY_MS  200U   /* 判定机器在动后的重试间隔 */
#define IMU_CALI_MAX_RETRY       10U    /* 最大重试次数；0 = 一直重试直到成功 */
/**
 * 静止判定阈值（陀螺仪原始 LSB 峰峰值）。
 * ±2000 dps 量程下 1 LSB ≈ 0.061 dps；传感器静止噪声峰峰值约 46~48 LSB，
 * 取 150 LSB（约 9 dps）以覆盖噪声，同时仍能识别手持晃动。
 */
#define IMU_CALI_STILL_THRESHOLD 150  /**< 静止判定阈值（LSB 峰峰值） */

/* ============================ IMU：陀螺仪低通滤波 ============================ */
/**
 * 陀螺仪一阶低通系数，作用于已减零偏的角速度（°/s）。
 * LPF.c 的公式为 Output = Alpha * Output_prev + (1 - Alpha) * Input，
 * 即 Alpha 是上一拍输出的权重；dt = 2 ms 时 0.8 对应 fc ≈ 20 Hz。
 * 代价是相位滞后约 8 ms、阶跃到 95% 约 28 ms，慢变姿态信号不受影响。
 * 设为 0 等于关闭滤波。
 */
#define IMU_GYRO_LPF_ALPHA       0.8f  /**< 陀螺仪低通系数 */

/* ============================ IMU：加速度计低通滤波 ============================ */
/**
 * 加速度计一阶低通系数（Alpha 语义同上）。
 * 加速度计是 roll / pitch 的唯一长期参考，其噪声直接进入 atan2 解算，
 * 因此比陀螺仪噪声更敏感。硬件带宽已降到 50 Hz，这里再加一层软件低通；
 * 0.8 对应 fc ≈ 20 Hz，与陀螺仪时间特性对齐，避免破坏互补滤波的相位关系。
 * 需要撞击 / 振动检测时把该值调小（0.5 → fc 80 Hz）。
 */
#define IMU_ACCEL_LPF_ALPHA      0.8f  /**< 加速度计低通系数 */

/* ============================ IMU：姿态解算（互补滤波） ============================ */
/*
 * 陀螺仪只给角速度，积分得到角度但会漂移；
 * 加速度计的重力方向为 roll / pitch 提供长期参考，二者按系数融合。
 */

/** 每拍把陀螺积分结果往加速度计参考角拉回的比例；时间常数 ≈ dt / Alpha ≈ 0.1 s。 */
#define ATT_CF_ALPHA              0.02f  /**< 互补滤波系数 */

/** 加速度模长偏离 1g 的允许偏差（m/s²）；超出时判定为加速或撞击，本帧跳过修正。 */
#define ATT_ACC_NORM_TOLERANCE    1.5f  /**< 加速度模长偏差容差（m/s²） */

/* ============================ IMU：yaw 抗漂 ============================ */
/*
 * roll / pitch 有加速度计兜底，yaw 只能纯积分，是漂移最快的量。
 * 采用「在线零偏跟踪 + 静止冻结积分」两道措施抑制漂移。
 */

/** 静止判定角速度阈值（°/s）：三轴角速度都低于此值才判定为静止。 */
#define ATT_STILL_GYRO_DPS        0.5f  /**< 静止判定角速度阈值（°/s） */

/** 连续多少帧静止才确认（防抖）：250 帧 × 2 ms = 0.5 s。 */
#define ATT_STILL_CONFIRM_FRAMES  250U  /**< 静止确认帧数 */

/** 零偏在线跟踪的一阶滤波系数；时间常数 ≈ dt / Alpha = 1 s，需足够慢以免吸收噪声。 */
#define ATT_BIAS_TRACK_ALPHA      0.002f  /**< 零偏在线跟踪系数 */

/** 1 = 确认静止后冻结 yaw 积分，避免零偏残差继续累积；0 = 只靠零偏跟踪。 */
#define ATT_YAW_FREEZE_WHEN_STILL 1  /**< 静止时冻结 yaw 积分 */

#endif /* APP_CONFIG_H */
