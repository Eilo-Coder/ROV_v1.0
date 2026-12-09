/**
  * @file    imu_task.c
  * @brief   BMI088 六轴采样（开机零偏校准 + 周期发布）
  * @note    入口函数 ImuTaskFunction 由 CubeMX 在 MX_FREERTOS_Init() 中以 osThreadNew 创建，
  *          函数名必须与 .ioc 的 Entry Function 逐字一致（As external 约定）。
  *          队列由 CubeMX 统一创建，本任务只使用句柄，严禁再次 osMessageQueueNew。
  *
  *          ------------------------------------------------------------------
  *          一、本任务当前做到哪一步
  *          ------------------------------------------------------------------
  *
 *          **采集层 + 姿态解算**：初始化 BMI088 → 陀螺仪零偏校准 → 每 2 ms 读一次六轴数据
 *          → 互补滤波算出 roll / pitch / yaw。
 *          六轴的物理量（m/s² / °/s）存在全局 `BMI088_Info` 里，
 *          姿态角存在全局 `Attitude_Info` 里，任何任务都能直接读。
  *
  *          **姿态角（roll / pitch / yaw）现在是真实值**，由 `Attitude.c` 的互补滤波算出：
 *          陀螺仪积分出角度，再用加速度计的重力方向修正 roll / pitch。
 *          yaw 只能纯积分、必然漂移（没有磁力计），这是无磁 IMU 的物理限制。
 *          更完整的四元数 EKF（`Quaternion.c` / `Kalman_Filter.c`）仍依赖 CMSIS-DSP 的
 *          `arm_math.h`，本工程没有接入，所以先用互补滤波顶上。
  *
  *          ------------------------------------------------------------------
  *          二、零漂是怎么处理的
  *          ------------------------------------------------------------------
  *
  *          陀螺仪零偏（静止时读数不为 0）如果不减掉，积分出来的角度会一直往一个方向
  *          漂。原来的驱动用三个**写死的预设值**，那是原工程某块板子量出来的，
  *          换板子或温度一变就不准。
  *
  *          现在改成开机自动校准：采 1000 个样本求均值，同时用峰峰值判断机器是否静止。
  *          机器在动时采到的是运动而不是零偏，所以会丢弃本次结果、延时后重试
  *          （参数都在 app_config.h：`IMU_CALI_*`）。
  *
  *          ⚠️ **校准期间不要动机器**，否则会一直重试，最长
  *          `IMU_CALI_MAX_RETRY × (采样约 1 s + 200 ms)` ≈ 12 s。
  *          校准失败时 `BMI088_Info.Offsets_Init` 保持 false，陀螺仪数据会带一个
  *          未修正的偏差——但本任务**不会**因此卡死，照常发布数据，
  *          上层可以通过 `Offsets_Init` 判断数据可信度。
  *
  *          ------------------------------------------------------------------
  *          三、数据不丢是怎么保证的
  *          ------------------------------------------------------------------
  *
  *          1. **SPI 读失败时整体放弃本帧**，不覆盖上一次的有效数据。
  *             驱动里先把加速度计、陀螺仪、温度都读进局部变量，芯片 ID 校验通过后
  *             才一次性写进结构体——不会出现"加速度是新的、陀螺仪是旧的"
  *             这种两个时间点拼在一起的数据。
  *          2. **队列用 xQueueOverwrite**（1 深邮箱）：只保留最新一帧，
  *             消费者永远拿到最新数据，不存在"队列满导致丢帧"或"读到过期数据"。
  *             这是本工程的统一约定，不是本任务特有的。
  *          3. **SPI1 只被本任务使用**（SPI2 是 W5500），不存在总线竞争。
  *          4. **周期用 osDelayUntil 绝对时刻**，任务被抢占后不会累积漂移，
  *             采样间隔始终是精确的 2 ms。
  *
  *          ------------------------------------------------------------------
  *          四、对外可读的数据
  *          ------------------------------------------------------------------
  *
 *            BMI088_Info.Accel[3]        加速度 m/s²（已换算，未做零偏修正）
 *            BMI088_Info.Gyro[3]         角速度 °/s（**已减去零偏**，已低通滤波）
 *            BMI088_Info.Temperature     温度 ℃
 *            BMI088_Info.MPU_Info        六轴 16 位原始值
 *            BMI088_Info.Offsets_Init    零偏校准是否成功
 *            Attitude_Info.roll_deg      横滚角（度）← **调试看这个**
 *            Attitude_Info.pitch_deg     俯仰角（度）← **调试看这个**
 *            Attitude_Info.yaw_deg       航向角（度，会漂）
 *            ImuMessageQueueHandle       roll/pitch/yaw（弧度）/temp
 *
 *          ⚠️ 陀螺仪是**角度制（°/s）**。以后接 AHRS（`Quaternion.c` 的
 *          QuaternionEKF_Update）时该函数要求 rad/s，传入前必须乘
 *          `BMI088_DEG_TO_RAD`（0.0174533），否则角度会大 57.3 倍。
  */
#include "imu_task.h"
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "app_config.h"
#include "app_queues.h"
#include "app_types.h"
#include "app_rov.h"
#include "bsp_gpio.h"
#include "bsp_spi.h"
#include "Bmi088.h"
#include "Attitude.h"

void ImuTaskFunction(void *argument)
{
    (void)argument;
    uint32_t tick;
    ImuMsg_t msg = {0};

    /* 传感器初始化。BMI088_Init() 内部会循环重试直到成功（SPI 通了才会返回），
       所以能走到下一行就说明硬件通路正常。 */
    BMI088_Init();

    /* 陀螺仪零偏校准。校准期间会 osDelay 让出 CPU，不会饿死其它任务；
       失败也不卡死——Offsets_Init 保持 false，上层据此判断数据可信度。 */
    (void)BMI088_CalibrateGyro(IMU_CALI_MAX_RETRY);

    /* 置位 ImuInit：led_task 的红灯读这一位，IMU 就绪后红灯会从 2 闪变成熄灭。
       App_RovSetStatus 是按位或，多个任务可以各自置位互不覆盖。
       只有校准成功才置位，避免"传感器还没准备好却显示正常"。 */
    if (BMI088_Info.Offsets_Init != false)
    {
        App_RovSetStatus(ImuInit);
    }

    /* 姿态解算器复位（角度清零、在线零偏估计清零）。
       后面第一帧有效数据会自动用加速度计初始化 roll / pitch。 */
    Attitude_Init();

    tick = osKernelGetTickCount();

    for (;;)
    {
        /* 读一次六轴 + 温度，结果写进全局 BMI088_Info。
           SPI 通信异常时驱动会整体放弃本帧、保留上一次的有效数据，
           所以这里无论成功与否都能继续跑，不会卡在总线错误上。 */
        BMI088_Info_Update(&BMI088_Info);

        /* 姿态解算：把角速度积分成角度，并用加速度计修正 roll / pitch。
           注意单位：BMI088_Info.Gyro 是 °/s，Attitude_Update 就要 °/s，
           内部再转弧度；输出的 Attitude_Info.*_deg 是度、*_rad 是弧度。
           ⚠️ 以后若换成 Quaternion.c 的 EKF，它要的是 rad/s，传入前必须乘 BMI088_DEG_TO_RAD。 */
        Attitude_Update(BMI088_Info.Gyro, BMI088_Info.Accel, (float)PERIOD_IMU_MS * 0.001f);

        /* 姿态角现在是真实值。队列是 1 深邮箱，xQueueOverwrite 保证消费者拿到的永远是最新一帧。
           ⚠️ ImuMsg_t 的 roll/pitch/yaw 单位是**弧度**（host_task.c 会乘 57.3 转度上报），
           不要把 Attitude_Info.*_deg 直接塞进来。 */
        msg.roll  = Attitude_Info.roll_rad;
        msg.pitch = Attitude_Info.pitch_rad;
        msg.yaw   = Attitude_Info.yaw_rad;
        msg.temp  = BMI088_Info.Temperature;
        (void)xQueueOverwrite(ImuMessageQueueHandle, &msg);

        /* 绝对时刻延时：被抢占后不会累积漂移，采样间隔始终是精确的 PERIOD_IMU_MS */
        tick += PERIOD_IMU_MS;
        osDelayUntil(tick);
    }
}
