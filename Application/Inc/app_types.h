/**
 * @file    app_types.h
 * @brief   应用层数据契约：跨任务消息结构体，以及模式/状态/告警位定义。
 * @note    结构体大小必须与 CubeMX 队列的 Item Size 逐一对应，
 *          本文件用 _Static_assert 在编译期锁定，字段变更会立即触发编译错误。
 */
#ifndef APP_TYPES_H
#define APP_TYPES_H

#include <stdint.h>

/* ================= 位定义 ================= */

/** @brief 仲裁后生效的控制源。 */
typedef enum
{
    Control_Src_None = 0,   /**< 全部离线，输出清零 */
    Control_Src_Sbus,       /**< SBUS 遥控器 */
    Control_Src_Ano,        /**< ANO 遥控 */
    Control_Src_Host,       /**< 上位机（MiniPC / 鲁班猫） */
} Control_Source_e;

/** 控制模式位（RovControl_t.Mode），可按位组合。 */
typedef enum
{
    RovLock          = 0,   /**< 锁定：推进器禁止输出 */
    RovStart         = 1,   /**< 解锁：允许推进器输出 */
    YawControl       = 2,   /**< 航向保持：AngleYaw 作为目标，SpeedYaw 不再生效 */
    DeepinControl    = 4,   /**< 定深控制：PositionZ 作为目标，SpeedZ 不再生效 */
    PitchRollControl = 8,   /**< 姿态自稳：俯仰/横滚闭环 */
    RadarIns         = 16,  /**< 雷达测距使能 */
    SbusEn           = 32,  /**< SBUS 遥控器使能 */
    FuzzyDepth       = 64,  /**< 深度环使用模糊 PID；清零则使用普通 PID */
} ModeType_e;

/** 告警位（RovStatus_t.Warning），可按位组合。 */
typedef enum
{
    Rovinit            = 0,  /**< 系统初始化告警 */
    RovNormal          = 1,  /**< 无告警 */
    ImuIniting         = 2,  /**< IMU 正在初始化 */
    PressrueDisconnect = 4,  /**< 深度传感器失联 */
    RemoteDisconnect   = 8,  /**< 遥控器失联 */
} WarningType_e;

/** 状态位（RovStatus_t.Status），可按位组合。 */
typedef enum
{
    RovInit       = 1,   /**< 系统已初始化 */
    ImuInit       = 2,   /**< IMU 初始化完成 */
    PressureInit  = 4,   /**< 深度传感器初始化完成 */
    RemoteInit    = 8,   /**< 遥控器初始化完成 */
    RemoteConnect = 16,  /**< 遥控器在线 */
    SbusConnect   = 32,  /**< SBUS 链路在线 */
    DbusConnect   = 64,  /**< DBUS 链路在线 */
    BlueConnect   = 128, /**< 蓝牙链路在线 */
    ImuCali       = 256, /**< IMU 零偏校准完成 */
    LowQuantity   = 512, /**< 电池电量低 */
} StatusType_e;

/** 雷达方位。 */
typedef enum
{
    InsModeFront = 1,  /**< 正前方 */
    InsModeBack,       /**< 正后方 */
    InsModeRight,      /**< 正右方 */
    InsModeLeft,       /**< 正左方 */
} InsMode_t;

/* ================= 消息结构体 ================= */

/** IMU 姿态快照 —— 队列 Item Size 16。 */
typedef struct
{
    float roll;   /**< 横滚（rad） */
    float pitch;  /**< 俯仰（rad） */
    float yaw;    /**< 航向（rad） */
    float temp;   /**< IMU 温度（摄氏度） */
} ImuMsg_t;

/** 深度快照 —— 队列 Item Size 16。 */
typedef struct
{
    float   depth;        /**< 水深（m） */
    int32_t temp;         /**< 深度传感器温度，原始刻度值 */
    float   speed;        /**< 垂直速度（m/s） */
    uint8_t connect_sta;  /**< 传感器在线标志：非 0 表示数据有效 */
} PressureMsg_t;

/** 四向测距 —— 队列 Item Size 16。 */
typedef struct
{
    int32_t FrontDistance;  /**< 前方距离（mm） */
    int32_t BackDistance;   /**< 后方距离（mm） */
    int32_t RightDistance;  /**< 右方距离（mm） */
    int32_t LeftDistance;   /**< 左方距离（mm） */
} RadarMsg_t;

/** 统一控制命令（ControlTask 发布，MoveTask 消费） —— 队列 Item Size 52。 */
typedef struct
{
    uint16_t Mode;        /**< 控制模式位组合，见 ModeType_e */
    int16_t  SpeedX;      /**< 横向平移速度指令，正 = 右 */
    int16_t  SpeedY;      /**< 前后速度指令，正 = 前进 */
    int16_t  SpeedZ;      /**< 垂向推力指令，正 = 下潜 */
    int16_t  PositionX;   /**< 横向位置目标（保留字段） */
    int16_t  PositionY;   /**< 纵向位置目标（保留字段） */
    float    PositionZ;   /**< 定深目标（m） */
    int16_t  SpeedRoll;   /**< 横滚角速度指令（保留字段） */
    int16_t  SpeedPitch;  /**< 俯仰角速度指令（保留字段） */
    int16_t  SpeedYaw;    /**< 偏航指令，上位机右转对应负值 */
    uint8_t  DepthInvalid; /**< 发布定深请求时反馈不可用。复用对齐空隙，队列仍为 52 字节 */
    float    AngleRoll;   /**< 横滚角目标（度） */
    float    AnglePitch;  /**< 俯仰角目标（度） */
    float    AngleYaw;    /**< 航向角目标（度） */
    int16_t  Servo0;      /**< 舵机 0 指令，抓爪开合 */
    int16_t  Servo1;      /**< 舵机 1 指令 */
    int16_t  Servo2;      /**< 舵机 2 指令 */
    int16_t  Servo3;      /**< 舵机 3 指令 */
    int16_t  Servo4;      /**< 舵机 4 指令 */
    int16_t  Servo5;      /**< 舵机 5 指令 */
    uint8_t  Led0;        /**< 灯光 0 亮度，0~100 */
    uint8_t  Led1;        /**< 灯光 1 亮度，0~100 */
    uint8_t  Source;      /**< 0 无，1 SBUS，2 ANO，3 上位机 */
    uint8_t  Neutral;     /**< 原始输入回中且关闭闭环，遥控器还需上锁 */
} RovControl_t;

/** 状态快照（供遥测/显示读取） —— 队列 Item Size 80。 */
typedef struct
{
    uint16_t Mode;              /**< 当前控制模式位组合 */
    uint16_t Status;            /**< 系统状态位组合，见 StatusType_e */
    float    SpeedX;            /**< 横向指令，无测速反馈 */
    float    SpeedY;            /**< 前后指令，无测速反馈 */
    float    SpeedZ;            /**< 手动 Z 指令，向下为正 */
    float    PositionX;         /**< 横向位置估计（保留字段） */
    float    PositionY;         /**< 纵向位置估计（保留字段） */
    float    PositionZ;         /**< 当前深度（m） */
    float    AngleRoll;         /**< 当前横滚角（度） */
    float    AnglePitch;        /**< 当前俯仰角（度） */
    float    AngleYaw;          /**< 当前航向角（度） */
    float    Voltage;           /**< 母线电压（V） */
    float    Current;           /**< 母线电流（A） */
    float    Electricity;       /**< 已用电量（Ah） */
    float    ImuTemperature;    /**< IMU 温度（摄氏度） */
    float    MS5837Temperature; /**< 深度传感器温度（摄氏度） */
    float    MS5837Depth;       /**< 深度传感器读数（m） */
    float    Humidity;          /**< 湿度（保留字段） */
    int16_t  Adc1;              /**< ADC 通道 1 原始值 */
    int16_t  Adc2;              /**< ADC 通道 2 原始值 */
    int16_t  Adc3;              /**< ADC 通道 3 原始值 */
    int16_t  Adc4;              /**< ADC 通道 4 原始值 */
    uint8_t  Warning;           /**< 告警位组合，见 WarningType_e */
} RovStatus_t;

/** SBUS 通道 —— 队列 Item Size 34。通道原始值 0~2047，中位约 1024。 */
typedef struct
{
    int16_t CH1;   /**< 左右平移 */
    int16_t CH2;   /**< 前后 */
    int16_t CH3;   /**< 垂向 / 定深增量 */
    int16_t CH4;   /**< 偏航 / 航向增量 */
    int16_t CH5;   /**< 三档拨杆：解锁与航向保持 */
    int16_t CH6;   /**< 拨杆：抓爪开合（边沿触发） */
    int16_t CH7;   /**< 拨杆：姿态保持与深度保持 */
    int16_t CH8;   /**< 舵机 1 通道 */
    int16_t CH9;   /**< 通道 9（备用） */
    int16_t CH10;  /**< 通道 10（备用） */
    int16_t CH11;  /**< 通道 11（备用） */
    int16_t CH12;  /**< 通道 12（备用） */
    int16_t CH13;  /**< 通道 13（备用） */
    int16_t CH14;  /**< 通道 14（备用） */
    int16_t CH15;  /**< 通道 15（备用） */
    int16_t CH16;  /**< 通道 16（备用） */
    uint8_t Connect;  /**< 接收机在线标志：非 0 表示数据有效 */
} SbusMsg_t;

/** ANO 遥控通道 —— 队列 Item Size 32。CH1~CH4 为 ±1000 的成品值。 */
typedef struct
{
    int16_t CH1;     /**< 左右平移 */
    int16_t CH2;     /**< 前后 */
    int16_t CH3;     /**< 垂向 */
    int16_t CH4;     /**< 偏航 / 航向增量 */
    int16_t Servo0;  /**< 舵机 0 指令 */
    int16_t Servo1;  /**< 舵机 1 指令 */
    int16_t Servo2;  /**< 舵机 2 指令 */
    int16_t Servo3;  /**< 舵机 3 指令 */
    int16_t Servo4;  /**< 舵机 4 指令 */
    int16_t Servo5;  /**< 舵机 5 指令 */
    int16_t ROLL;    /**< 横滚通道原始值 */
    int16_t PITCH;   /**< 俯仰通道原始值 */
    int16_t Led0;    /**< 灯光 0 亮度指令 */
    int16_t Led1;    /**< 灯光 1 亮度指令 */
    uint8_t lock;    /**< 解锁标志：非 0 允许推进器输出 */
    uint8_t clear;   /**< 清除标志（保留字段） */
    uint8_t Connect; /**< 接收机在线标志：非 0 表示数据有效 */
} AnoRemoteMsg_t;

/** 串口原始帧 —— 队列 Item Size 201。 */
typedef struct
{
    uint8_t rx_number;    /**< 本帧有效字节数 */
    uint8_t rx_buff[200]; /**< 帧数据缓冲区 */
} UsartData_TypeDef;

/* ================= 编译期尺寸校验（对应 CubeMX 队列 Item Size） ================= */
_Static_assert(sizeof(ImuMsg_t)       == 16,  "ImuMsg_t 必须 16 字节");
_Static_assert(sizeof(PressureMsg_t)  == 16,  "PressureMsg_t 必须 16 字节");
_Static_assert(sizeof(RadarMsg_t)     == 16,  "RadarMsg_t 必须 16 字节");
_Static_assert(sizeof(RovControl_t)   == 52,  "RovControl_t 必须 52 字节");
_Static_assert(sizeof(RovStatus_t)    == 80,  "RovStatus_t 必须 80 字节");
_Static_assert(sizeof(SbusMsg_t)      == 34,  "SbusMsg_t 必须 34 字节");
_Static_assert(sizeof(AnoRemoteMsg_t) == 32,  "AnoRemoteMsg_t 必须 32 字节");
_Static_assert(sizeof(UsartData_TypeDef) == 201, "UsartData_TypeDef 必须 201 字节");

#endif /* APP_TYPES_H */
