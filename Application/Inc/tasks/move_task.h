/**
  * @file    move_task.h
  * @brief   四轴 PID 闭环 + 推进器混控 + DShot 输出
  */
#ifndef MOVE_TASK_H
#define MOVE_TASK_H

#ifdef __cplusplus
extern "C" {
#endif

/* ========================== 运行状态 ========================== */

/** @brief 电调预热状态。 */
typedef enum
{
    Move_Arm_NotStarted = 0,  /**< 还没开始预热 */
    Move_Arm_Warming,         /**< 预热中（只发零油门帧） */
    Move_Arm_Ready,           /**< 预热完成，允许输出 */
} Move_ArmState_e;

/**
 * @brief 安全拦截原因位。
 * @note  任一位被置起，本拍八路推力全部清零并停转。
 */
typedef enum
{
    Move_Block_None         = 0,
    Move_Block_NotArmed     = 1,   /**< 电调还没预热完 */
    Move_Block_ImuNotReady  = 2,   /**< IMU 未校准，姿态不可信 */
    Move_Block_NotStarted   = 4,   /**< Mode 里没有 RovStart（上位机/遥控器没解锁） */
    Move_Block_Stale        = 8,   /**< 仲裁任务或运动帧停更 */
    Move_Block_Neutral      = 32,  /**< 等待当前控制源回中 */
    Move_Block_OutputFault  = 64,  /**< DShot 初始化或 DMA 故障 */
    Move_Block_DepthInvalid = 16,  /**< 开了定深但深度数据无效 */
} Move_SafetyBit_e;

/**
  * @brief  四轴 PID 闭环 + 推进器混控 + DShot 输出
  * @param  argument 未使用（CMSIS-RTOS V2 线程入口固定签名）
  * @note   由 CubeMX 的 MX_FREERTOS_Init() 创建，不要手工 osThreadNew。
  */
void MoveTaskFunction(void *argument);

#ifdef __cplusplus
}
#endif

#endif /* MOVE_TASK_H */
