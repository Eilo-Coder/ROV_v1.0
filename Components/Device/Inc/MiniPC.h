/**
  ******************************************************************************
  * @file    MiniPC.h
  * @brief   上位机（MiniPC / 鲁班猫）与主控板通信协议 —— 设备层编解码
  * @details 依据《水下系统电机闭环通信协议》实现，分三块：
  *            接收  MiniPC_UART_Init() 注册 USART6 缓冲，MiniPC_Data_Check() 周期调用
  *            发送  MiniPC_SendAck() 发遥测应答（物理通道固定为 USART6）
  *            数据  解析后做"映射 ±1000 -> 一阶低通 -> 死区"，结果用 MiniPC_GetCtrl() 取
  *          本文件不直接碰 HAL，不含队列 / 任务逻辑，串口部分只依赖 bsp_uart.h。
  *
  *          ┌──────────────── 下行（上位机 -> 主控，功能码 0xC1，共 17 字节）────────────────
  *          7F F7 01 C1 0B | B1 B2 B3 B4 B5 B6 B7 B8 B9 B10 B11 | CKSUM
  *            B1 前进   B2 后退   B3 左平移  B4 右平移
  *            B5 左转   B6 右转   B7 上升    B8 下降      (0x00~0xFF)
  *            B9 运动状态  Bit0=定深姿态使能  Bit1=自稳开关
  *            B10 灯光 0x00~0xFF    B11 预留
  *          校验 CKSUM = B1+…+B11（**只累加数据区**，与协议示例 0x42 一致）。
  *
  *          ┌──────────────── 上行（主控 -> 上位机，功能码 0xD1，共 13 字节）────────────────
  *          7F F7 01 D1 07 | B1 | B2 B3 | B4 B5 | B6 B7 | CKSUM
  *            B1    运动状态位  Bit0~Bit7 = 前/后/左平移/右平移/左转/右转/上/下，1 = 运动
  *            B2B3  姿态角 Data1 = (B2<<8)|B3      编码见下表
  *            B4B5  深度   Data2 = (B4<<8)|B5
  *            B6B7  温度   Data3 = (B6<<8)|B7
  *
  *          ┌──────────────── 上行三个 16 位量的编码契约 ────────────────
  *          协议文档只写了 uint16，没给单位。下表是本工程的实现，
  *          **换上位机前必须和对方逐条核对**，改动只动下方宏：
  *
  *            量      公式                       范围             说明
  *            姿态角  (角度 + 180) × 100        0 ~ 36000      0.01°/LSB，-180°→0，0°→18000，+180°→36000
  *            深度    米 × 100                   0 ~ 65535      0.01 m/LSB，最大 655.35 m，向下为正
  *            温度    ℃ × 100                    0 ~ 65535      0.01 ℃/LSB，负温钳到 0
  *
  *          姿态角只有一个 16 位槽位，默认发 **艏向 Yaw**（ROV 定深时 Roll/Pitch 接近 0，
  *          界面上最有用的是航向）；要换发 Roll/Pitch 改 MINIPC_ATTITUDE_SELECT。
  *
  *          ┌──────────────── 其他功能码 ────────────────
  *          上位机还会周期发 0xC4（辅助控制，21 字节，地址 0x06，**全帧累加**校验）。
  *          本层不解析它的内容，只做两件事：识别为合法帧后整帧跳过，
  *          以及把它算作"链路活着"。原因见 MINIPC_LINK_LOST_CHECKS 的说明。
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

/**
 * @brief 接收累积缓冲大小。
 * @note  DMA 每次 IDLE 都从 buf[0] 重启，所以"一帧被 IDLE 切成两段"时后半段会覆盖前半段。
 *        设备层自己留一块跨调用存活的累积区，把每次 TakeFrame 拿到的字节**追加**进来，
 *        再从里面扫描完整帧，这样粘包 / 断帧 / 噪声前缀都能正确处理。
 *        64（单次 DMA 上限）+ 16（不足一帧的尾巴）= 80，取 128 留足余量。
 */
#define MINIPC_RX_ACC_NUM            128U

/** 应答帧发送周期（ms）。HostTaskFunction 按 tick 计时，到点就发一帧 0xD1。 */
#define MINIPC_ACK_PERIOD_MS         100U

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
 * @brief 连续多少次 Data_Check 没收到任何合法帧判为失联。
 *        HostTaskFunction 50ms 调一次 -> 40 次 = 2s。
 * @note  链路跟踪统计的是**任意功能码的合法帧**（含 0xC4），不是只看 0xC1：
 *        上位机 0xC1 的发送频率远低于 0xC4，只看 0xC1 会把上位机误判成失联，
 *        导致 linked 反复掉 0 -> ControlTask_Function 清零 Mode -> 推进器不出力。
 */
#define MINIPC_LINK_LOST_CHECKS     40U

/* ========================== 协议常量 ========================== */

#define MINIPC_HEAD0            0x7FU   /**< 帧头字节 0 */
#define MINIPC_HEAD1            0xF7U   /**< 帧头字节 1 */
#define MINIPC_ADDR             0x01U   /**< 设备地址 */

#define MINIPC_FUNC_CTRL        0xC1U   /**< 功能码：上位机下发控制 */
#define MINIPC_FUNC_ACK         0xD1U   /**< 功能码：主控应答遥测 */

#define MINIPC_CTRL_PAYLOAD     11U     /**< 下行数据长度 0x0B */
#define MINIPC_ACK_PAYLOAD      7U      /**< 上行数据长度 0x07 */

#define MINIPC_CTRL_FRAME       (5U + MINIPC_CTRL_PAYLOAD + 1U)  /**< 17 */
#define MINIPC_ACK_FRAME        (5U + MINIPC_ACK_PAYLOAD  + 1U)  /**< 13 */

/** 通用帧识别允许的最大数据区长度（防长度字节是噪声时越界）。 */
#define MINIPC_GENERIC_MAX_PAYLOAD  32U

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
    uint8_t linked;     /**< 1 = 近期收到合法帧；0 = 超过 MINIPC_LINK_LOST_CHECKS 没数据 */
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

/**
 * @brief 共用串口时的"旁路协议"钩子：扫描到非 0x7F F7 帧时交给其它协议解析。
 * @param buf 帧起点
 * @param avail 从 buf 起可读字节数
 * @return 成功消费的字节数（>0）；返回 0 表示不是本协议的帧，MiniPC 继续逐字节扫
 * @note  USART6 同时接上位机(7F F7)与 ANO(AA) 时，由 ano_receive_task 在初始化时注册。
 *        钩子只做解析、不发包，且不得修改 buf。
 */
typedef uint16_t (*MiniPC_AltFrameHook)(const uint8_t *buf, uint16_t avail);

/** 注册旁路协议钩子；传 NULL 取消。无需调用也正常工作。 */
void MiniPC_SetAltHook(MiniPC_AltFrameHook hook);

/* ========================== 接口函数 ========================== */

/* ---------- 接收 ---------- */

extern uint8_t MiniPC_Rx_Buf[MINIPC_RX_BUF_NUM];   /**< DMA 直接写入的接收缓冲 */

/**
 * @brief  复位内部状态、把 MiniPC_Rx_Buf 注册给 USART6、绑定串口发送通道。
 * @note   调度器启动前调一次（App_Init）。
 */
void MiniPC_UART_Init(void);

/**
 * @brief  MiniPC 接收处理，每次调用做三件事：取字节 -> 扫描成帧 -> 解析+数据处理。
 * @retval true = 本次收到至少一帧 0xC1 控制帧；false = 无新字节或没扫出 0xC1
 * @note   必须周期调用（HostTaskFunction 50ms）：失联判定靠调用次数计。
 *         **不要求单次 IDLE 长度恰好 17**：内部用累积区拼接，粘包（一帧接一帧）、
 *         断帧（一帧被 IDLE 切开）、噪声前缀都能正确处理。
 */
bool MiniPC_Data_Check(void);

/** @brief 取最近一帧（已滤波/死区）的常量指针，供 ControlTask_Function 直接读 ±1000 的轴向量。 */
const MiniPC_Ctrl_t *MiniPC_GetCtrl(void);

/* ---------- 发送 ---------- */

/**
 * @brief  用已绑定的 USART6 通道发送任意原始字节帧（共用串口的旁路协议用）。
 * @param  buf 数据首地址
 * @param  len 字节数（需 <= BSP_UART_TX_MAX）
 * @retval true = 已交给硬件；false = 参数错 / 通道忙 / 未绑定
 * @note   ANO 等旁路协议通过本接口发帧，不要在任务层直接调 BSP_UART_Send，
 *         否则两路发送会绕过同一忙标志互相覆盖。
 */
bool MiniPC_SendRaw(const uint8_t *buf, uint16_t len);

/**
 * @brief  组帧并发送一帧遥测应答（0xD1，13 字节，非阻塞）。
 * @param  tel 已用真实单位填好的遥测结构
 * @retval true = 已交给硬件；false = 参数错 / 上一帧还没发完 / 通道未绑定
 * @note   调用方按 MINIPC_ACK_PERIOD_MS 定周期，本函数不计时。
 */
bool MiniPC_SendAck(const MiniPC_Telemetry_t *tel);

/**
 * @brief  由控制指令算出应答帧 B1 的运动状态位（哪几个方向有指令就置哪几位）。
 * @note   用的是滤波+死区之后的轴向量，所以手抖引起的小量不会被报成"在动"；
 *         失联（linked = 0）时全 0。
 */
uint8_t MiniPC_MotionBits(const MiniPC_Ctrl_t *ctrl);

#ifdef __cplusplus
}
#endif

#endif /* DEVICE_MINIPC_H */
