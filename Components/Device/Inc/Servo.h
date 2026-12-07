/**
  ******************************************************************************
  * @file    Servo.h
  * @brief   六路舵机输出映射 —— 设备层（限幅 + 低通 + 零位偏移 → PWM 脉宽）
  * @details 从旧工程 User/Control/servo.c 移植，按新工程分层：
  *            - 本层只做"命令 → 脉宽"的纯映射，不碰队列 / 任务 / RovStart 逻辑
  *            - PWM 物理输出交给 BSP（bsp_pwm.h）
  *            - 任务层（servo_task.c）决定哪几路使能、命令从哪来
  *
  *          映射契约（与旧工程一致）：
  *            命令 ±1000 → 零位 1500us ± 1000us → 500~2500us
  *            一阶低通系数 0.1（新值权重 0.1，历史 0.9），首次更新直接建立基线
  *
  *          ⚠️ 软件限幅不能替代机械行程校准。首次上电必须脱负载，
  *             逐路确认零位与方向，否则错误零位会造成堵转或机构损坏。
  ******************************************************************************
  */
#ifndef DEVICE_SERVO_H
#define DEVICE_SERVO_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/** 低通系数：新命令权重。0.1 = 平滑，1.0 = 直通（与旧工程 filter(0.1f) 一致）。 */
#ifndef SERVO_LPF_ALPHA
#define SERVO_LPF_ALPHA          0.1f
#endif

/** 命令限幅（±1000），与 app_config.h 的 SERVO_CMD_LIMIT 保持同值。 */
#define SERVO_CMD_LIMIT          1000

/**
 * @brief 初始化舵机输出：全部置于中位，并建立滤波基线。
 * @note  PWM 定时器本身由 BSP_Init() 启动；这里只定输出值。
 */
void Servo_Init(void);

/**
 * @brief 更新六路舵机命令。
 * @param[in] cmd 六路命令数组，每路范围 ±SERVO_CMD_LIMIT（超范围自动钳位）
 * @note  内部按通道做低通，再映射到 500~2500us 写入 PWM。
 *        调用方负责决定哪些路需要更新（如未解锁时冻结前四路）。
 */
void Servo_Update(const int16_t cmd[6]);

#ifdef __cplusplus
}
#endif

#endif /* DEVICE_SERVO_H */
