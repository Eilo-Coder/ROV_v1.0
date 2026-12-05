/**
  * @file    app_types.h
  * @brief   应用层数据契约：全部跨任务消息结构体与位定义。
  * @note    结构体大小必须与 CubeMX 队列的 Item Size 逐一对应，本文件用
  *          _Static_assert 在编译期锁定；改字段会立刻编译报错，避免队列
  *          截断这类极难排查的问题。
  */
#ifndef APP_TYPES_H
#define APP_TYPES_H

#include <stdint.h>

/* ================= 位定义 ================= */

/** 控制模式位（RovControl_t.Mode）。 */
typedef enum
{
    RovLock          = 0,
    RovStart         = 1,
    YawControl       = 2,
    DeepinControl    = 4,
    PitchRollControl = 8,
    RadarIns         = 16,
    SbusEn           = 32,
} ModeType_e;

/** 告警位（RovStatus_t.Warning）。 */
typedef enum
{
    Rovinit            = 0,
    RovNormal          = 1,
    ImuIniting         = 2,
    PressrueDisconnect = 4,
    RemoteDisconnect   = 8,
} WarningType_e;

/** 状态位（RovStatus_t.Status）。 */
typedef enum
{
    RovInit       = 1,
    ImuInit       = 2,
    PressureInit  = 4,
    RemoteInit    = 8,
    RemoteConnect = 16,
    SbusConnect   = 32,
    DbusConnect   = 64,
    BlueConnect   = 128,
    ImuCali       = 256,
    LowQuantity   = 512,
} StatusType_e;

/** 雷达方位。 */
typedef enum
{
    InsModeFront = 1,
    InsModeBack,
    InsModeRight,
    InsModeLeft,
} InsMode_t;

/* ================= 消息结构体 ================= */

/** IMU 姿态快照 —— 队列 Item Size 16。 */
typedef struct
{
    float roll;
    float pitch;
    float yaw;
    float temp;
} ImuMsg_t;

/** 深度快照 —— Item Size 16。 */
typedef struct
{
    float   depth;
    int32_t temp;
    float   speed;
    uint8_t connect_sta;
} PressureMsg_t;

/** 四向测距 —— Item Size 16。 */
typedef struct
{
    int32_t FrontDistance;
    int32_t BackDistance;
    int32_t RightDistance;
    int32_t LeftDistance;
} RadarMsg_t;

/** 统一控制命令（ControlTask 发布） —— Item Size 52。 */
typedef struct
{
    uint16_t Mode;
    int16_t  SpeedX;
    int16_t  SpeedY;
    int16_t  SpeedZ;
    int16_t  PositionX;
    int16_t  PositionY;
    float    PositionZ;
    int16_t  SpeedRoll;
    int16_t  SpeedPitch;
    int16_t  SpeedYaw;
    float    AngleRoll;
    float    AnglePitch;
    float    AngleYaw;
    int16_t  Servo0;
    int16_t  Servo1;
    int16_t  Servo2;
    int16_t  Servo3;
    int16_t  Servo4;
    int16_t  Servo5;
    uint8_t  Led0;
    uint8_t  Led1;
    uint8_t  Cycle;
} RovControl_t;

/** 状态快照（供遥测/显示读取） —— Item Size 80。 */
typedef struct
{
    uint16_t Mode;
    uint16_t Status;
    float    SpeedX;
    float    SpeedY;
    float    SpeedZ;
    float    PositionX;
    float    PositionY;
    float    PositionZ;
    float    AngleRoll;
    float    AnglePitch;
    float    AngleYaw;
    float    Voltage;
    float    Current;
    float    Electricity;
    float    ImuTemperature;
    float    MS5837Temperature;
    float    MS5837Depth;
    float    Humidity;
    int16_t  Adc1;
    int16_t  Adc2;
    int16_t  Adc3;
    int16_t  Adc4;
    uint8_t  Warning;
} RovStatus_t;

/** SBUS 通道 —— Item Size 34。 */
typedef struct
{
    int16_t CH1;
    int16_t CH2;
    int16_t CH3;
    int16_t CH4;
    int16_t CH5;
    int16_t CH6;
    int16_t CH7;
    int16_t CH8;
    int16_t CH9;
    int16_t CH10;
    int16_t CH11;
    int16_t CH12;
    int16_t CH13;
    int16_t CH14;
    int16_t CH15;
    int16_t CH16;
    uint8_t Connect;
} SbusMsg_t;

/** 上位机指令 —— Item Size 11。 */
typedef struct
{
    uint8_t MoveFront;
    uint8_t MoveBack;
    uint8_t MoveLeft;
    uint8_t MoveRight;
    uint8_t MoveLeftTurn;
    uint8_t MoveRightTurn;
    uint8_t MoveUp;
    uint8_t MoveDown;
    uint8_t CtrlStatus;
    uint8_t LedCtrl;
    uint8_t MoveNull;
} HostReceiveMsg_t;

/** ANO 遥控通道 —— Item Size 32。 */
typedef struct
{
    int16_t CH1;
    int16_t CH2;
    int16_t CH3;
    int16_t CH4;
    int16_t Servo0;
    int16_t Servo1;
    int16_t Servo2;
    int16_t Servo3;
    int16_t Servo4;
    int16_t Servo5;
    int16_t ROLL;
    int16_t PITCH;
    int16_t Led0;
    int16_t Led1;
    uint8_t lock;
    uint8_t clear;
    uint8_t Connect;
} AnoRemoteMsg_t;

/** 串口原始帧 —— Item Size 201。 */
typedef struct
{
    uint8_t rx_number;
    uint8_t rx_buff[200];
} UsartData_TypeDef;

/* ================= 编译期尺寸校验（对应 CubeMX 队列 Item Size） ================= */
_Static_assert(sizeof(ImuMsg_t)       == 16,  "ImuMsg_t 必须 16 字节");
_Static_assert(sizeof(PressureMsg_t)  == 16,  "PressureMsg_t 必须 16 字节");
_Static_assert(sizeof(RadarMsg_t)     == 16,  "RadarMsg_t 必须 16 字节");
_Static_assert(sizeof(RovControl_t)   == 52,  "RovControl_t 必须 52 字节");
_Static_assert(sizeof(RovStatus_t)    == 80,  "RovStatus_t 必须 80 字节");
_Static_assert(sizeof(SbusMsg_t)      == 34,  "SbusMsg_t 必须 34 字节");
_Static_assert(sizeof(HostReceiveMsg_t) == 11, "HostReceiveMsg_t 必须 11 字节");
_Static_assert(sizeof(AnoRemoteMsg_t) == 32,  "AnoRemoteMsg_t 必须 32 字节");
_Static_assert(sizeof(UsartData_TypeDef) == 201, "UsartData_TypeDef 必须 201 字节");

#endif /* APP_TYPES_H */
