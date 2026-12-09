/**
  * @file    bsp_dshot.h
  * @brief   八路 DShot 数字电调输出（TIM1_CH1~4 + TIM3_CH1~4，DMA 驱动）。
  *
  * @details
  *          ┌──────────────── 硬件资源（CubeMX 已配好，本驱动只改预分频）────────────────
  *          TIM1_CH1  PE9    TIM1_CH2  PE11   TIM1_CH3  PE13   TIM1_CH4  PE14
  *          TIM3_CH1  PB4    TIM3_CH2  PB5    TIM3_CH3  PB0    TIM3_CH4  PB1
  *          DMA：TIM1 用 DMA2_Stream3/2/6/4，TIM3 用 DMA1_Stream4/5/7/2（全部已使能中断）。
  *
  *          ┌──────────────── ⚠️ 两个定时器时钟不同 ────────────────
  *          本板 SYSCLK = 168 MHz，APB1 = 42 MHz、APB2 = 84 MHz。
  *          定时器时钟 = 2 × APB 频率（APB 分频系数 > 1 时），所以：
  *              TIM1（挂在 APB2）= 2 × 84  = **168 MHz**
  *              TIM3（挂在 APB1）= 2 × 42  = **84 MHz**
  *          同一个 DShot 速率在两个定时器上需要**不同的预分频值**，否则一半推进器
  *          转速会差一倍（表现为"四个转、四个不转"或"方向乱"）。
  *          本驱动按各定时器的真实时钟分别计算预分频，见 bsp_dshot.c 的 BSP_DShot_CalcPrescaler()。
  *
  *          ┌──────────────── DShot 帧格式 ────────────────
  *          16 位 = 11 位油门 + 1 位遥测请求 + 4 位 CRC（按半字节异或）。
  *          每个位用定时器比较值表示：bit0 高电平占 1/3 周期，bit1 占 2/3 周期
  *          （30/60/90）。
  *          帧后补 2 个 0 比较值作为复位间隔，所以 DMA 缓冲长度是 18。
  *
  * @warning 首次上电务必**断开推进器**或把机体固定住，逐一单路低推力验证方向和量程。
  *          混控符号、桨叶转向、方向系数三者必须作为一个整体验证，只改一项可能造成翻转。
  */
#ifndef BSP_DSHOT_H
#define BSP_DSHOT_H

#include <stdint.h>
#include <stdbool.h>

/** 推进器路数。 */
#define BSP_DSHOT_MOTOR_COUNT        8U  /**< 推进器路数 */

/** DShot 有效油门编码范围（11 位油门）。 */
#define BSP_DSHOT_MIN_THROTTLE       48U     /**< 最小有效油门，低于此值电调不认 */
#define BSP_DSHOT_MAX_THROTTLE       2047U   /**< 最大油门 */

/** 推力指令的满量程（BSP_DShot_Write 的输入范围 ±999）。 */
#define BSP_DSHOT_THRUST_LIMIT       999  /**< 推力指令满量程 */

/**
 * @brief 推进器索引。
 * @note  顺序同时决定三件事，**三者必须保持一致**：
 *          1. 混控公式的输出下标（move_task.c）
 *          2. 本文件下方的通道映射表（BSP_DShot_ChannelMap）
 *          3. 实际接线（哪个电机插在哪个引脚）
 *        换接线时只改通道映射表，不要动枚举顺序。
 */
typedef enum
{
    BSP_PROP_LEFT_FRONT        = 0,  /**< 左前   -> TIM1_CH1 / PE9  */
    BSP_PROP_LEFT_MIDDLE       = 1,  /**< 左中   -> TIM1_CH2 / PE11 */
    BSP_PROP_LEFT_BACK         = 2,  /**< 左后   -> TIM1_CH3 / PE13 */
    BSP_PROP_RIGHT_FRONT       = 3,  /**< 右前   -> TIM1_CH4 / PE14 */
    BSP_PROP_RIGHT_MIDDLE      = 4,  /**< 右中   -> TIM3_CH1 / PB4  */
    BSP_PROP_RIGHT_BACK        = 5,  /**< 右后   -> TIM3_CH2 / PB5  */
    BSP_PROP_EIGHT_LEFT_MIDDLE = 6,  /**< 八推左中 -> TIM3_CH3 / PB0  */
    BSP_PROP_EIGHT_RIGHT_MIDDLE= 7,  /**< 八推右中 -> TIM3_CH4 / PB1  */
} BSP_PropIndex_e;

/**
 * @brief DShot 速率。
 * @note  必须与电调固件配置一致；不确定就用 DSHOT300（兼容性最好）。
 *        ⚠️ DSHOT600 在本板**无法精确产生**：TIM3 只有 84 MHz，
 *        56 MHz 载波需要 84/56 = 1.5 分频，不是整数。此时驱动会自动降到 DSHOT300
 *        并把 BSP_DShot_RateDowngraded 置 1。
 */
typedef enum
{
    BSP_DSHOT150 = 0,   /**< 155.6 kHz，载波 14 MHz */
    BSP_DSHOT300,       /**< 311.1 kHz，载波 28 MHz（推荐） */
    BSP_DSHOT600,       /**< 622.2 kHz，载波 56 MHz（本板 TIM3 做不到，会降级） */
} BSP_DShotRate_e;

/* ========================== 可调参数 ========================== */

/**
 * @brief 输出方向系数（+1 或 -1）。
 * @note  装反一个电机就把它对应的系数改成 -1，**不要**去改混控公式的符号。
 */
#define BSP_DSHOT_DIR_LEFT_FRONT          (+1)  /**< 左前推进器方向系数 */
#define BSP_DSHOT_DIR_LEFT_MIDDLE         (+1)  /**< 左中推进器方向系数 */
#define BSP_DSHOT_DIR_LEFT_BACK           (+1)  /**< 左后推进器方向系数 */
#define BSP_DSHOT_DIR_RIGHT_FRONT         (+1)  /**< 右前推进器方向系数 */
#define BSP_DSHOT_DIR_RIGHT_MIDDLE        (+1)  /**< 右中推进器方向系数 */
#define BSP_DSHOT_DIR_RIGHT_BACK          (+1)  /**< 右后推进器方向系数 */
#define BSP_DSHOT_DIR_EIGHT_LEFT_MIDDLE   (+1)  /**< 八推布局左中推进器方向系数 */
#define BSP_DSHOT_DIR_EIGHT_RIGHT_MIDDLE  (+1)  /**< 八推布局右中推进器方向系数 */

/**
 * @brief 整机输出取反系数。
 * @note  与单路方向系数是两个独立维度：先乘单路方向系数，再乘这个整机符号。
 *        调整全机方向时改这里；调整单台推进器方向时改对应的 BSP_DSHOT_DIR_*。
 */
#define BSP_DSHOT_GLOBAL_SIGN             (-1)  /**< 整机输出符号 */

/**
 * @brief 推力低通系数：新值权重（0~1）。
 * @note  滤波公式为 out = NEW_WEIGHT * 新值 + (1 - NEW_WEIGHT) * 上一次输出。
 *        0.2 偏柔，能抑制启动冲击但响应偏慢；0.5~1.0 更跟手，1.0 等于关闭滤波。
 */
#define BSP_DSHOT_LPF_NEW_WEIGHT          0.2f  /**< 推力低通新值权重 */

/** 低于此绝对值的输出直接清零，避免低推力区电机嗡嗡响（0 = 关闭）。 */
#define BSP_DSHOT_ZERO_SNAP               1.0f  /**< 推力零值吸附阈值 */

/* ========================== 运行状态 ========================== */

/**
 * @brief DShot 速率降级标志，可在调试器中直接观察。
 * @note  DShot 是**单向**协议，本驱动没有接收电调遥测的硬件通道，
 *        所以驱动内部只有"我们发出了什么"，**没有真实转速**。
 *        想看电机实际转速需要电调支持双向 DShot 并另配输入捕获引脚。
 */
extern uint8_t BSP_DShot_RateDowngraded;   /**< 1 = 请求的速率无法精确产生，已自动降级 */

/* ========================== 接口函数 ========================== */

/**
 * @brief  初始化八路 DShot 输出。
 * @param  rate 目标 DShot 速率，见 BSP_DShotRate_e
 * @note   调用后**不会**立刻输出油门，只是把定时器预分频/自动重装值按目标速率重设、
 *         启动八路 PWM、注册 DMA 完成回调。首次发送要靠 BSP_DShot_Write()。
 * @note   电调上电需要先连续收到一段"零油门"帧才会解锁，这一段由上层任务负责
 *         （见 move_task.c 的预热逻辑），本函数不阻塞。
 */
void BSP_DShot_Init(BSP_DShotRate_e rate);

/**
 * @brief  把八路推力指令编码并发送一帧 DShot。
 * @param  thrust 八路推力指令，范围 ±999；**函数会就地修改这个数组**
 *                （依次施加方向系数、整机符号、低通滤波、限幅）。
 * @note   内部把推力映射为 DShot 油门：非负 -> 48 + v（48~1047），
 *         负 -> 1048 - v（1048~2047）。0 恒落在 48（最小有效油门），
 *         不会落到电调不认的 0 编码。
 */
void BSP_DShot_Write(int16_t thrust[BSP_DSHOT_MOTOR_COUNT]);

/**
 * @brief  全部推进器停转（发最小油门 48），但**持续发送**保持电调不解锁。
 * @note   直接清空低通历史值，避免停转后残留的滤波尾巴让电机慢慢转。
 */
void BSP_DShot_StopAll(void);

#endif /* BSP_DSHOT_H */
