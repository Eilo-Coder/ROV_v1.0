/**
  ******************************************************************************
  * @file    MiniPC.h
  * @brief   水下鲁班猫（MiniPC / 上位机）与主控板通信协议 —— 设备层编解码
  * @details 依据《水下系统电机闭环通信协议》实现，分三块：
  *            接收  MiniPC_UART_Init() 注册 USART6 缓冲，MiniPC_Data_Check() 周期调用
  *            发送  MiniPC_SendAck() 发遥测应答，物理通道通过 MiniPC_BindTransport() 绑定
  *            数据  解析后做"映射 ±1000 -> 一阶低通 -> 死区"，结果用 MiniPC_GetCtrl() 取
  *          本文件不直接碰 HAL，不含队列 / 任务逻辑，串口部分只依赖 bsp_uart.h。
  *
  *          ┌──────────────── 下行（鲁班猫 -> 主控，功能码 0xC1，共 17 字节）────────────────
  *          7F F7 01 C1 0B | B1 B2 B3 B4 B5 B6 B7 B8 B9 B10 B11 | CKSUM
  *            B1 前进   B2 后退   B3 左平移  B4 右平移
  *            B5 左转   B6 右转   B7 上升    B8 下降      (0x00~0xFF)
  *            B9 运动状态  Bit0=定深姿态使能  Bit1=自稳开关
  *            B10 灯光 0x00~0xFF    B11 预留
  *
  *          ┌──────────────── 上行（主控 -> 鲁班猫，功能码 0xD1，共 13 字节）────────────────
  *          7F F7 01 D1 07 | B1 | B2 B3 | B4 B5 | B6 B7 | CKSUM
  *            B1    运动状态位  Bit0~Bit7 = 前/后/左平移/右平移/左转/右转/上/下，1 = 运动
  *            B2B3  姿态角 Data1 = (B2<<8)|B3      编码见下表
  *            B4B5  深度   Data2 = (B4<<8)|B5
  *            B6B7  温度   Data3 = (B6<<8)|B7
  *
  *          ┌──────────────── 上行三个 16 位量的编码契约 ────────────────
  *          协议文档只写了 uint16，没给单位（原文"根据实际数据格式为准"）。
  *          下表是本工程的实现，**换上位机前必须和对方逐条核对**，改动只动下方宏：
  *
  *            量      公式                       范围             说明
  *            姿态角  (角度 + 180) × 100        0 ~ 36000      0.01°/LSB，-180°→0，0°→18000，+180°→36000
  *            深度    米 × 100                   0 ~ 65535      0.01 m/LSB，最大 655.35 m，向下为正
  *            温度    ℃ × 100                    0 ~ 65535      0.01 ℃/LSB，负温钳到 0
  *
  *          姿态角只有一个 16 位槽位，默认发 **艏向 Yaw**（ROV 定深时 Roll/Pitch 接近 0，
  *          界面上最有用的是航向）；要换发 Roll/Pitch 改 MINIPC_ATTITUDE_SELECT。
  *
  *          ┌──────────────── 协议文档自相矛盾的两处 ────────────────
  *          1) 上行数据长度：正文写 0x07，表格写 0x6。7 字节才能装下
  *             "状态1 + 姿态2 + 深度2 + 温度2"，故取 0x07。
  *          2) 校验范围：正文写"所有字节相加"，但示例控制帧
  *             7F F7 01 C1 0B 01 02 03 04 05 06 07 08 09 0A 0B XX，XX = 0x42，
  *             0x42 = 1+2+…+11 **只累加了数据区**。示例是文档里唯一能验证的向量，
  *             默认按示例（只累加数据区）实现；如需匹配正文把
  *             MINIPC_CKSUM_INCLUDE_HEADER 置 1。
  ******************************************************************************
  */
#ifndef DEVICE_MINIPC_H
#define DEVICE_MINIPC_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

/* ========================== 可调参数 ========================== */

/** USART6 DMA 接收缓冲大小（一帧 17 字节，留余量防粘包/噪声）。 */
#define MINIPC_RX_BUF_NUM            64U

/** 应答帧发送周期（ms）。Host_Task 按 tick 计时，到点就发一帧 0xD1。 */
#define MINIPC_ACK_PERIOD_MS         100U

/**
 * @brief 校验是否把「帧头~长度」也计入累加。0 = 只累加数据区（默认，与协议示例 0x42 一致）；1 = 全帧累加。
 */
#ifndef MINIPC_CKSUM_INCLUDE_HEADER
#define MINIPC_CKSUM_INCLUDE_HEADER  0
#endif

/* ---- 上行遥测的编码比例（见文件头的编码契约表） ---- */
#define MINIPC_ANGLE_SCALE           100.0f  /**< 姿态角：0.01°/LSB */
#define MINIPC_ANGLE_OFFSET_DEG      180.0f  /**< 姿态角偏置：-180° 映射到 0 */
#define MINIPC_DEPTH_SCALE           100.0f  /**< 深度：0.01 m/LSB */
#define MINIPC_DEPTH_OFFSET_M        0.0f    /**< 深度偏置（m），水面为 0 */
#define MINIPC_TEMP_SCALE            100.0f  /**< 温度：0.01 ℃/LSB */
#define MINIPC_TEMP_OFFSET_C         0.0f    /**< 温度偏置（℃） */

/** 上行姿态角槽位发哪一个角：0 = Yaw 艏向（默认），1 = Roll，2 = Pitch。 */
#ifndef MINIPC_ATTITUDE_SELECT
#define MINIPC_ATTITUDE_SELECT       0
#endif

/**
 * @brief 一阶低通系数，Q8 定点（0~256）。y += a*(x-y)。
 *        256 = 不滤波直通；64 = 0.25 倍，偏柔；越小越"黏"但延迟越大。
 */
#define MINIPC_LPF_ALPHA_Q8         64U

/** 死区阈值（±1000 制）：绝对值小于它的轴输出置 0，消手抖。0 = 关闭。 */
#define MINIPC_DEADBAND             30U

/**
 * @brief 连续多少次 Data_Check 没收到合法帧判为失联。
 *        Host_Task 50ms 调一次 -> 10 次 = 500ms。
 */
#define MINIPC_LINK_LOST_CHECKS     10U

/** 是否编译逐字节流式解析器（CDC / USB 这类没有 IDLE 中断的通道才需要）。 */
#ifndef MINIPC_USE_STREAM_PARSER
#define MINIPC_USE_STREAM_PARSER    0
#endif

/* ========================== 协议常量 ========================== */

#define MINIPC_HEAD0            0x7FU   /**< 帧头字节 0 */
#define MINIPC_HEAD1            0xF7U   /**< 帧头字节 1 */
#define MINIPC_ADDR             0x01U   /**< 设备地址 */

#define MINIPC_FUNC_CTRL        0xC1U   /**< 功能码：鲁班猫下发控制 */
#define MINIPC_FUNC_ACK         0xD1U   /**< 功能码：主控应答遥测 */

#define MINIPC_CTRL_PAYLOAD     11U     /**< 下行数据长度 0x0B */
#define MINIPC_ACK_PAYLOAD      7U      /**< 上行数据长度 0x07 */

#define MINIPC_CTRL_FRAME       (5U + MINIPC_CTRL_PAYLOAD + 1U)  /**< 17 */
#define MINIPC_ACK_FRAME        (5U + MINIPC_ACK_PAYLOAD  + 1U)  /**< 13 */

/** 运动状态字节（下行 B9）的位定义。 */
#define MINIPC_STAT_DEPTH_HOLD  0x01U   /**< Bit0：1=开启定深姿态 */
#define MINIPC_STAT_STABILIZE   0x02U   /**< Bit1：1=开启自稳 */

/** 应答帧 B1「运动状态位」的位定义（与协议 Bit0~Bit7 一一对应）。 */
#define MINIPC_MOTION_FRONT     0x01U   /**< Bit0 前进   */
#define MINIPC_MOTION_BACK      0x02U   /**< Bit1 后退   */
#define MINIPC_MOTION_LEFT      0x04U   /**< Bit2 左平移 */
#define MINIPC_MOTION_RIGHT     0x08U   /**< Bit3 右平移 */
#define MINIPC_MOTION_LTURN     0x10U   /**< Bit4 左转   */
#define MINIPC_MOTION_RTURN     0x20U   /**< Bit5 右转   */
#define MINIPC_MOTION_UP        0x40U   /**< Bit6 上升   */
#define MINIPC_MOTION_DOWN      0x80U   /**< Bit7 下降   */

/* ========================== 数据结构 ========================== */

/**
 * @brief 下行控制指令。轴向量已做"映射 -> 滤波 -> 死区"，范围 ±1000。
 * @note  raw[] 与 app 层 HostReceiveMsg_t **字节布局完全一致**（11 个 uint8_t），
 *        任务层可以直接 memcpy 进队列。
 */
typedef struct
{
    int16_t forward;    /**< 前后：+1000 前进  ~ -1000 后退 */
    int16_t strafe;     /**< 平移：+1000 右移    ~ -1000 左移 */
    int16_t yawrate;    /**< 转向：+1000 右转    ~ -1000 左转 */
    int16_t vertical;   /**< 垂向：+1000 上升    ~ -1000 下降 */
    uint8_t depth_hold; /**< 1 = 定深姿态使能 */
    uint8_t stabilize;  /**< 1 = 自稳开启 */
    uint8_t light;      /**< 灯光 0~255 */
    uint8_t reserved;   /**< 预留字节，原样透传 */
    uint8_t linked;     /**< 1 = 近期收到合法帧；0 = 超过 MINIPC_LINK_LOST_CHECKS 没数据 */
    uint8_t raw[MINIPC_CTRL_PAYLOAD]; /**< 原始 11 字节，便于透传/调试 */
} MiniPC_Ctrl_t;

/**
 * @brief 上行遥测（组帧前由任务层用**真实物理单位**填好，编码由设备层完成）。
 * @note  角度用「度」而不是弧度；深度向下为正，水面 = 0。拿不到数据的量填 0。
 */
typedef struct
{
    float roll_deg;     /**< 横滚角（°），范围 -180 ~ 180   */
    float pitch_deg;    /**< 纵倾角（°），范围 -90 ~ 90     */
    float yaw_deg;      /**< 艏向角（°），范围 -180 ~ 180   */
    float depth_m;      /**< 深度（m），向下为正            */
    float temp_c;       /**< 水温（℃）                      */
    uint8_t motion;     /**< 运动状态位，用 MiniPC_MotionBits() 算 */
} MiniPC_Telemetry_t;

/** @brief 收发统计，现场判断"到底是没收到、校验不过，还是发不出去"。 */
typedef struct
{
    uint32_t frames_ok;   /**< 收到的合法帧数 */
    uint32_t err_len;     /**< IDLE 收到的长度不是 17（断帧/粘包/噪声） */
    uint32_t err_cksum;   /**< 长度对但帧头/校验不过 */
    uint32_t tx_ok;       /**< 成功交给硬件的应答帧数 */
    uint32_t tx_busy;     /**< 发送时上一帧还没发完被拒的次数 */
} MiniPC_Stats_t;

/** @brief 物理发送函数类型：返回 1 = 已交给硬件，0 = 忙/失败。 */
typedef uint8_t (*MiniPC_SendFn)(const uint8_t *buf, uint16_t len);

/* ========================== 接口函数 ========================== */

/* ---------- 接收 ---------- */

extern uint8_t MiniPC_Rx_Buf[MINIPC_RX_BUF_NUM];   /**< DMA 直接写入的接收缓冲 */

/**
 * @brief  复位内部状态、把 MiniPC_Rx_Buf 注册给 USART6、绑定串口发送通道。
 * @note   调度器启动前调一次（App_Init）。
 */
void MiniPC_UART_Init(void);

/**
 * @brief  MiniPC 接收处理，每次调用做三件事：取帧 -> 判断 -> 解析+数据处理。
 * @retval true = 本次收到一帧合法数据；false = 无新帧或帧不合法
 * @note   必须周期调用（Host_Task 50ms）：失联判定靠调用次数计。
 */
bool MiniPC_Data_Check(void);

/** @brief 取最近一帧（已滤波/死区）的常量指针，供 Control_Task 直接读 ±1000 的轴向量。 */
const MiniPC_Ctrl_t *MiniPC_GetCtrl(void);

/* ---------- 发送 ---------- */

/**
 * @brief  绑定物理发送通道（默认已绑到 USART6；换 USB CDC 时传自己的发送函数）。
 * @retval true = 绑定成功
 */
bool MiniPC_BindTransport(MiniPC_SendFn send_fn);

/**
 * @brief  组帧并发送一帧遥测应答（0xD1，13 字节，非阻塞）。
 * @param  tel 已用真实单位填好的遥测结构
 * @retval true = 已交给硬件；false = 参数错 / 上一帧还没发完 / 通道未绑定
 * @note   调用方按 MINIPC_ACK_PERIOD_MS 定周期，本函数不计时。
 */
bool MiniPC_SendAck(const MiniPC_Telemetry_t *tel);

/**
 * @brief  只组帧不发送（调试 / 用别的通道发时用）。
 * @retval 实际写入字节数（13），缓冲不够返回 0
 */
uint16_t MiniPC_BuildAck(const MiniPC_Telemetry_t *tel, uint8_t *buf, uint16_t cap);

/**
 * @brief  由控制指令算出应答帧 B1 的运动状态位（哪几个方向有指令就置哪几位）。
 * @note   用的是滤波+死区之后的轴向量，所以手抖引起的小量不会被报成"在动"；
 *         失联（linked = 0）时全 0。等 Control_Task / 混控写好后，改成按推进器实际输出生成更准确。
 */
uint8_t MiniPC_MotionBits(const MiniPC_Ctrl_t *ctrl);

/* ---------- 上行编码 / 解码（纯函数，鲁班猫那边按同样的公式反算） ---------- */

/** 角度（°）-> Data1：先加偏置再放大，四舍五入并钳到 0~65535。 */
uint16_t MiniPC_EncodeAngle(float deg);
/** 深度（m）-> Data2。 */
uint16_t MiniPC_EncodeDepth(float depth_m);
/** 温度（℃）-> Data3。 */
uint16_t MiniPC_EncodeTemp(float temp_c);

/** Data1 -> 角度（°）。 */
float MiniPC_DecodeAngle(uint16_t raw);
/** Data2 -> 深度（m）。 */
float MiniPC_DecodeDepth(uint16_t raw);
/** Data3 -> 温度（℃）。 */
float MiniPC_DecodeTemp(uint16_t raw);

/* ---------- 统计 ---------- */

const MiniPC_Stats_t *MiniPC_GetStats(void);
void MiniPC_ResetStats(void);

/* ---------- 可选：流式逐字节解析（MINIPC_USE_STREAM_PARSER = 1 时编译） ---------- */

#if (MINIPC_USE_STREAM_PARSER != 0)
typedef enum
{
    MINIPC_RX_WAIT = 0,   /**< 已消耗该字节，尚未成帧（正常） */
    MINIPC_RX_FRAME,      /**< 收到一帧合法控制指令 */
    MINIPC_RX_ERR_ADDR,   /**< 地址不匹配，已重同步 */
    MINIPC_RX_ERR_FUNC,   /**< 功能码不是 0xC1，已重同步 */
    MINIPC_RX_ERR_LEN,    /**< 数据长度不是 0x0B，已重同步 */
    MINIPC_RX_ERR_CKSUM,  /**< 校验失败，已丢弃该帧 */
} MiniPC_RxResult_e;

void MiniPC_ResetParser(void);
MiniPC_RxResult_e MiniPC_FeedByte(uint8_t byte, MiniPC_Ctrl_t *out);
#endif /* MINIPC_USE_STREAM_PARSER */

/* 编译期锁定：raw 必须正好 11 字节，否则说明载荷定义被改动过 */
typedef char MiniPC_raw_size_check[(sizeof(((MiniPC_Ctrl_t *)0)->raw) == MINIPC_CTRL_PAYLOAD) ? 1 : -1];

#ifdef __cplusplus
}
#endif

#endif /* DEVICE_MINIPC_H */
