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
  *            B9 运动状态  Bit0=定深  Bit1=俯仰横滚自稳
  *            B10 灯光 0x00~0xFF    B11 预留
  *          校验兼容载荷累加及 GST 使用的整帧累加（不含校验字节）。
  *
  *          上行默认按 2603 的 42 字节布局，每 50 ms 一帧。
  *          7F F7 01 D1 24，偏移 5 为有符号小端厘米，9 起依次为俯仰、横滚、航向、
  *          三轴加速度（小端 float32），33 起为舵机、灯、温度和电压。末字节全帧累加。
  *          仅对旧的 13 字节接收端设 MINIPC_SHORT_ACK=1。
  *
  *          ┌──────────────── 其他功能码 ────────────────
  *          上位机还会周期发 0xC4（辅助控制，21 字节，地址 0x06，**全帧累加**校验）。
  *          C4 仅更新辅助灯光与链路状态，运动指令必须由 C1 刷新。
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

/** USART6 任务侧读缓冲大小：一次 BSP_UART_Read() 最多取这么多字节。 */
#define MINIPC_RX_BUF_NUM            64U

/**
 * @brief 接收累积缓冲大小。
 * @note  BSP 的环形缓冲只保证"字节不丢"，不保证"一帧完整"，所以设备层自己留一块
 *        跨调用存活的累积区，把每次读到的字节**追加**进来，再从里面扫描完整帧，
 *        这样粘包 / 断帧 / 噪声前缀都能正确处理。
 *        64（单次读取上限）+ 16（不足一帧的尾巴）= 80，取 128 留足余量。
 */
#define MINIPC_RX_ACC_NUM            128U

/** 应答帧发送周期（ms）。HostTaskFunction 按 tick 计时，到点就发一帧 0xD1。 */
#ifndef MINIPC_SHORT_ACK
#define MINIPC_SHORT_ACK             0
#endif
#define MINIPC_ACK_PERIOD_MS         (MINIPC_SHORT_ACK ? 100U : 50U)

/* 仅用于兼容 13 字节短帧。 */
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
#define MINIPC_VERTICAL_ALPHA_Q8    128U  /* 只加快升沉轴，回中立即清零 */

/* B1..B8 是字节，但 GST 发的是百分数。2603 的 HostEn 也按 1 格 = 10 处理。
   保留上位机总限速和各方向限速。使用完整 8 位量程的其他上位机可设为 255。 */
#ifndef MINIPC_MOTION_FULL_SCALE
#define MINIPC_MOTION_FULL_SCALE    100
#endif

/** 死区阈值（±1000 制）：绝对值小于它的轴输出置 0，消手抖。0 = 关闭。 */
#define MINIPC_DEADBAND             30U

#define MINIPC_LINK_TIMEOUT_MS      2000U

/* ========================== 协议常量 ========================== */

#define MINIPC_HEAD0            0x7FU   /**< 帧头字节 0 */
#define MINIPC_HEAD1            0xF7U   /**< 帧头字节 1 */
#define MINIPC_ADDR             0x01U   /**< 设备地址 */

#define MINIPC_FUNC_CTRL        0xC1U   /**< 功能码：上位机下发控制 */
#define MINIPC_FUNC_ACK         0xD1U   /**< 功能码：主控应答遥测 */

#define MINIPC_CTRL_PAYLOAD     11U     /**< 下行数据长度 0x0B */
#define MINIPC_ACK_PAYLOAD      (MINIPC_SHORT_ACK ? 7U : 36U)

#define MINIPC_CTRL_FRAME       (5U + MINIPC_CTRL_PAYLOAD + 1U)  /**< 17 */
#define MINIPC_ACK_FRAME        (5U + MINIPC_ACK_PAYLOAD  + 1U)  /**< GST 42，旧版 13 */

/** 通用帧识别允许的最大数据区长度（防长度字节是噪声时越界）。 */
#define MINIPC_GENERIC_MAX_PAYLOAD  32U

/**
 * @brief 旁路钩子的"半帧"返回值。
 * @note  钩子确认 buf 起点是本协议的帧头、但 avail 还不够一整帧时返回它，
 *        扫描器会 break 保留尾巴等下一次拼接，而不是把帧头当噪声跳过去。
 *        **必须用这个值，不能返回 0**：返回 0 会被当成"不是我的帧"，帧头被吃掉，
 *        这一帧就永久丢了。
 */
#define MINIPC_ALT_NEED_MORE        0xFFFFU

/** 运动状态字节（下行 B9）的位定义。 */
#define MINIPC_STAT_DEPTH_HOLD  0x01U   /**< Bit0：1=开启定深 */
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
    uint8_t depth_hold; /**< 1 = 定深使能 */
    uint8_t stabilize;  /**< 1 = 自稳开启 */
    uint8_t light;      /**< 灯光 0~255 */
    uint8_t linked;     /**< 最近收到过合法帧，供通信指示灯使用 */
    uint8_t motion_valid; /**< C1 未超时 */
    uint8_t neutral;    /**< 原始四轴居中（与定深/自稳开关无关） */
    uint32_t motion_tick; /**< 最近 C1 的系统毫秒数 */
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
    float accel[3];     /**< 传感器 X、Y、Z 加速度，m/s² */
    float voltage;      /**< V */
    int16_t servo[4];
    uint8_t led[2];
    uint8_t motion;     /**< 运动状态位，用 MiniPC_MotionBits() 算 */
} MiniPC_Telemetry_t;

/**
 * @brief 共用串口时的"旁路协议"钩子：扫描到非 0x7F F7 帧时交给其它协议解析。
 * @param buf 帧起点
 * @param avail 从 buf 起可读字节数
 * @return 成功消费的字节数（>0）；返回 0 表示不是本协议的帧，MiniPC 继续逐字节扫；
 *         返回 MINIPC_ALT_NEED_MORE 表示"是本协议的帧头但字节还没到齐"，
 *         扫描器会保留尾巴等下一次拼接。
 * @note  USART6 同时接上位机(7F F7)与 ANO(AA) 时，由 ano_receive_task 在初始化时注册。
 *        钩子只做解析、不发包，且不得修改 buf。
 */
typedef uint16_t (*MiniPC_AltFrameHook)(const uint8_t *buf, uint16_t avail);

/** 注册旁路协议钩子；传 NULL 取消。无需调用也正常工作。 */
void MiniPC_SetAltHook(MiniPC_AltFrameHook hook);

/* ========================== 接口函数 ========================== */

/* ---------- 接收 ---------- */

extern uint8_t MiniPC_Rx_Buf[MINIPC_RX_BUF_NUM];   /**< 任务侧读缓冲，非 DMA 落地缓冲 */

/* ---------- 调试镜像（全局，watch 用，不参与业务逻辑） ---------- */

/**
 * @brief 下列全局变量是内部 static 状态（s_ctrl / s_acc_len）的镜像，
 *        每个 HostTask 周期刷新一次，只给调试器 watch 用，业务代码不要读。
 *
 *        典型排查顺序：
 *          g_dbg_any_cnt 不涨            -> 物理层/波特率问题，一帧合法帧都没识别出来
 *          g_dbg_any_cnt 涨、c1_cnt 不涨 -> 上位机只发了 0xC4，没发 0xC1（四个轴永远为 0）
 *          c1_cnt 涨但 g_dbg_ctrl 轴为 0 -> 上位机数据本身是 0，或被死区/低通吃掉
 *          g_dbg_ctrl.linked == 0        -> 失联，Control_FromHost 会直接清零输出
 */
extern MiniPC_Ctrl_t g_dbg_ctrl;      /**< s_ctrl 的镜像：四个轴 + light + linked */
extern uint16_t      g_dbg_acc_len;   /**< 累积区当前有效字节数 */
extern uint16_t      g_dbg_read_len;  /**< 最近一次 BSP_UART_Read() 取到的字节数 */
extern uint32_t      g_dbg_c1_cnt;    /**< 累计解析出的 0xC1 控制帧数 */
extern uint32_t      g_dbg_any_cnt;   /**< 累计识别出的任意合法帧数（含 0xC4） */

/**
 * @brief 第二轮调试镜像：用于区分"上位机没发 0xC1"和"0xC1 校验算法不匹配"。
 *
 *        any_cnt 涨但 c1_cnt 不涨时看这几项：
 *          g_dbg_last_func == 0xC1 且 g_dbg_c1_fail_cnt > 0
 *              -> 上位机在发 0xC1，但校验算法与"只累加数据区"不一致；
 *                 比对 g_dbg_last_ck 与 g_dbg_ck_pay / g_dbg_ck_full，值相等的那一个就是正确算法
 *          g_dbg_last_func == 0xC4    -> 上位机压根没发 0xC1（0xC4 内容不解析，轴永远为 0）
 *          g_dbg_head_cnt == 0        -> 一次帧头都没命中，物理层问题
 *          g_dbg_noise_cnt 持续很大   -> 字节在到达帧头前就被逐字节丢掉了（波特率/载波丢包）
 */
extern uint32_t g_dbg_head_cnt;     /**< 扫描时命中 0x7F 0xF7 帧头的次数 */
extern uint32_t g_dbg_c1_fail_cnt;  /**< 7F F7 01 C1 0B 字段全对、但严格校验不过的次数 */
extern uint32_t g_dbg_noise_cnt;    /**< 被当成噪声 / 假帧头逐字节跳过的次数 */
extern uint8_t  g_dbg_last_func;    /**< 最近一帧的功能码 */
extern uint8_t  g_dbg_last_addr;    /**< 最近一帧的地址字节 */
extern uint8_t  g_dbg_last_plen;    /**< 最近一帧的数据长度字节 */
extern uint8_t  g_dbg_last_ck;      /**< 最近一帧里带的校验字节 */
extern uint8_t  g_dbg_ck_pay;       /**< 按"只累加数据区"算出的校验值 */
extern uint8_t  g_dbg_ck_full;      /**< 按"全帧累加"算出的校验值 */
extern uint16_t g_dbg_frame_len;    /**< g_dbg_frame 里有效字节数 */
extern uint8_t  g_dbg_frame[40];    /**< 最近一帧被识别时的原始字节 */

/**
 * @brief 第三轮调试镜像：0xC1 已能解析，但四个轴恒为 0（帧里 B1~B8 全 0）。
 *
 *        下位机链路已通，摇杆值要么上位机没填进 0xC1 的 B1~B8，
 *        要么放在**另一帧**里（例如地址 0x02 / 0x03 的左/右主手帧）。看这几项：
 *          g_dbg_c1_frame[5..12]  -> 0xC1 的 B1~B8（前进/后退/左移/右移/左转/右转/上升/下降）
 *                                    推摇杆时这里不变 = 上位机没把摇杆值填进 0xC1
 *          g_dbg_oth_cnt 在涨     -> 上位机在发非 0xC1 的帧，看 g_dbg_oth_addr / g_dbg_oth_func
 *          g_dbg_oth_frame        -> 那一帧的原始字节，摇杆值可能就在里面
 *          g_dbg_raw              -> 最近一次读到的原始字节（不区分帧），看链路全貌
 */
extern uint8_t  g_dbg_raw[64];       /**< 最近一次 BSP_UART_Read() 读到的原始字节（不区分帧） */
extern uint16_t g_dbg_raw_len;       /**< g_dbg_raw 里有效字节数 */
extern uint8_t  g_dbg_c1_frame[17];  /**< 最近一帧 0xC1 原始字节：[5..12] = B1~B8 四个轴 */
extern uint8_t  g_dbg_oth_frame[32]; /**< 最近一帧非 0xC1 合法帧的原始字节 */
extern uint16_t g_dbg_oth_len;       /**< g_dbg_oth_frame 里有效字节数 */
extern uint8_t  g_dbg_oth_addr;      /**< 最近一帧非 0xC1 帧的地址字节 */
extern uint8_t  g_dbg_oth_func;      /**< 最近一帧非 0xC1 帧的功能码 */
extern uint32_t g_dbg_oth_cnt;       /**< 非 0xC1 合法帧累计次数 */

/**
 * @brief  复位内部状态、启动 USART6 的 DMA+IDLE 接收、绑定串口发送通道。
 * @note   调度器启动前调一次（App_Init）。接收环形缓冲由 BSP 内部持有。
 */
void MiniPC_UART_Init(void);

/**
 * @brief  MiniPC 接收处理，每次调用做三件事：取字节 -> 扫描成帧 -> 解析+数据处理。
 * @retval true = 本次收到至少一帧 0xC1 控制帧；false = 无新字节或没扫出 0xC1
 * @note   在 HostTask 中周期调用，按系统毫秒数判断超时。
 *         **不要求单次读到的长度恰好 17**：内部用累积区拼接，粘包（一帧接一帧）、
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
 * @brief  组帧并发送一帧遥测应答（0xD1，默认 42 字节，非阻塞）。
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
