/**
  ******************************************************************************
  * @file    AnoDT.h
  * @brief   ANO 地面站协议 —— 纯编解码层（与硬件/队列/RTOS 无关）
  * @details 实现「遥控接收 + 基础遥测」所需的最小协议子集：
  *            - 本层只做帧校验、解析、组帧，不碰 BSP / 队列 / 任务
  *            - 上层（ano_receive_task / ano_send_task）负责取字节、投队列、发帧
  *
  *          线协议帧格式（与匿名地面站一致）：
  *            AA | 设备ID | 目标地址 | 帧ID | 长度低 | 长度高 | 负载... | SUM1 | SUM2
  *            长度字段 = 总帧长 - 8；SUM1 = Σ(前 len-2 字节)，SUM2 = Σ(SUM1 累加过程)
  *
  *          支持的帧：
  *            接收 0x40 遥控（14 个 int16 通道 + 命令）、0xE0 解锁/上锁/清角、0x00 Check
  *            发送 0x03 姿态（roll/pitch/yaw ×100 + 状态）、0x05 高度/深度、0x00 Check 应答
  ******************************************************************************
  */
#ifndef DEVICE_ANO_DT_H
#define DEVICE_ANO_DT_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

/* ---- 线协议常量 ---- */
#define ANO_FRAME_HEAD         0xAAU  /**< 帧头字节 */
#define ANO_DEVICE_ID          0x01U  /**< 设备 ID */
#define ANO_ADDR_SWJ           0xAFU  /**< 目标地址（SWJ） */

#define ANO_FRAME_ID_CHECK     0x00U  /**< Check 帧 ID */
#define ANO_FRAME_ID_ATT       0x03U  /**< 姿态帧 ID */
#define ANO_FRAME_ID_HEIGHT    0x05U  /**< 高度/深度帧 ID */
#define ANO_FRAME_ID_REMOTE    0x40U  /**< 遥控帧 ID */
#define ANO_FRAME_ID_CMD       0xE0U  /**< 命令帧 ID */

/** 单帧最大字节数（遥控帧 36 + 余量）。 */
#define ANO_FRAME_MAX          64U  /**< 单帧最大字节数 */

/**
 * @brief 解析结果：一帧 ANO 遥控/命令数据。
 * @note  字段与 app_types.h 的 AnoRemoteMsg_t 一一对应，上层可直接 memcpy。
 */
typedef struct
{
    int16_t CH1;  /**< 左右平移通道 */
    int16_t CH2;  /**< 前后通道 */
    int16_t CH3;  /**< 垂向通道 */
    int16_t CH4;  /**< 偏航通道 */
    int16_t Servo0;  /**< 舵机 0 指令 */
    int16_t Servo1;  /**< 舵机 1 指令 */
    int16_t Servo2;  /**< 舵机 2 指令 */
    int16_t Servo3;  /**< 舵机 3 指令 */
    int16_t Servo4;  /**< 舵机 4 指令 */
    int16_t Servo5;  /**< 舵机 5 指令 */
    int16_t ROLL;  /**< 横滚通道原始值 */
    int16_t PITCH;  /**< 俯仰通道原始值 */
    int16_t Led0;  /**< 灯光 0 亮度 */
    int16_t Led1;  /**< 灯光 1 亮度 */
    uint8_t lock;  /**< 解锁标志 */
    uint8_t clear;  /**< 清除标志 */
    uint8_t ConnectState;  /**< 接收机在线标志 */
} AnoDtRemote_t;

/**
 * @brief 校验并解析一帧 ANO 数据。
 * @param[in]  frame 完整帧首地址（含 0xAA 头与两个校验字节）
 * @param[in]  len   帧字节数
 * @param[out] out   解析出的遥控数据（只有返回 true 时有效）
 * @retval true  = 合法且是遥控/命令帧，out 已更新
 * @retval false = 长度/校验不合法，或非本层关心的帧（如 Check 查询）
 * @note   本函数会在需要应答时通过 out 附带信息由上层发 Check；
 *         纯解析层不发任何数据。调用方保证 frame 可读至少 len 字节。
 */
bool AnoDT_Parse(const uint8_t *frame, uint16_t len, AnoDtRemote_t *out);

/**
 * @brief 组一帧姿态遥测（0x03）：roll/pitch/yaw（度×100，小端）+ 状态字节。
 * @param[in]  roll_deg / pitch_deg / yaw_deg 姿态角（度）
 * @param[in]  state    状态字节（地面站按位显示，填 0 即可）
 * @param[out] buf      输出缓冲
 * @param[in]  cap      缓冲容量
 * @return 实际帧字节数；cap 不足返回 0
 */
uint16_t AnoDT_BuildAttitude(float roll_deg, float pitch_deg, float yaw_deg,
                            uint8_t state, uint8_t *buf, uint16_t cap);

/**
 * @brief 组一帧高度/深度遥测（0x05）：bar / add / fuse（三个 int32，单位由上层约定）+ 状态。
 * @note  当前无气压计：bar 与 add 填深度（cm），fuse 填深度（cm），state 填 0。
 */
uint16_t AnoDT_BuildHeight(int32_t depth_cm, uint8_t state, uint8_t *buf, uint16_t cap);

/**
 * @brief 组一帧 Check 应答（0x00）。
 * @param[in]  dest_addr 目标地址（通常取请求帧的设备地址）
 * @param[in]  cid       请求帧 ID
 * @param[in]  sum1      请求帧 SUM1
 * @param[in]  sum2      请求帧 SUM2
 */
uint16_t AnoDT_BuildCheck(uint8_t dest_addr, uint16_t cid, uint8_t sum1, uint8_t sum2,
                          uint8_t *buf, uint16_t cap);

#ifdef __cplusplus
}
#endif

#endif /* DEVICE_ANO_DT_H */
