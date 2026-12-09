/**
  ******************************************************************************
  * @file    MS5837.h
  * @brief   MS5837-30BA 压力/温度传感器驱动
  * @details 从旧工程 2603-WBROV-EDU-Firmware/User/Sensor/ms5837 移植，按新工程约定：
  *            - **软件 I2C 走 BSP 层**（BSP/bsp_soft_i2c.h），本驱动不直接碰 GPIO。
  *              引脚是 PB10=SCL / PB11=SDA，配置在 bsp_soft_i2c.c 的 s_bus_cfg[BSP_SI2C_1]；
  *              换引脚只改那一行，本文件不用动
  *            - PROM 上电读 6 组校准系数并做 CRC4 校验，失败不进入闭环
  *            - 二阶温度补偿按 datasheet / BlueRobotics 参考实现，用 int64 避免溢出
  *            - 深度输出**米**（新工程定深阈值 0.5~8.0 m 依赖此单位），
  *              温度输出 **0.01℃ 整数**（host_task 按 HOST_PRESSURE_TEMP_SCALE=0.01 还原）
  *
  *          ⚠️ 深度是"相对水面"值：水面基准在水面首次测量时锁定。
  *             上电时若传感器已浸水，深度零点会偏，需在空气中重新上电标定。
  ******************************************************************************
  */
#ifndef DEVICE_MS5837_H
#define DEVICE_MS5837_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

/** 水的密度（kg/m³）。淡水取 1000，海水约 1029，按实际水体改。 */
#ifndef MS5837_WATER_DENSITY
#define MS5837_WATER_DENSITY      1000.0f
#endif

/** 标准重力加速度（m/s²）。 */
#define MS5837_GRAVITY            9.80665f

/**
 * @brief 一次采样的结果。
 * @note  temp 存 0.01℃ 整数（2350 = 23.50℃），与 PressureMsg_t.temp / 遥测编码契约一致。
 *        depth 单位米，向下为正；pressure_mbar 为绝对压力（调试用，业务代码不用）。
 */
typedef struct
{
    float    depth_m;       /**< 相对水面深度（m），向下为正 */
    int32_t  temp;          /**< 温度，0.01℃/LSB */
    float    pressure_mbar; /**< 绝对压力（mbar），调试用 */
} MS5837_Data_t;

/**
 * @brief 复位传感器、读 PROM 校准系数并校验 CRC4。
 * @retval true = 初始化成功，可以调用 MS5837_Read()
 * @note   调度器启动后调用（内部用 DWT 延时 + osDelay）；失败时不得进入定深闭环。
 */
bool MS5837_Init(void);

/**
 * @brief 读一次 D1(压力)/D2(温度)，补偿后输出深度与温度。
 * @param[out] data 调用方提供的有效结构
 * @retval true  = 本帧数据有效
 * @retval false = I2C 通信失败或数据超范围，调用方应保留上一次有效值
 * @note   两个 ADC 转换各需约 8.2 ms（OSR=4096），本函数阻塞等待，任务周期需 >= 20 ms。
 */
bool MS5837_Read(MS5837_Data_t *data);

#ifdef __cplusplus
}
#endif

#endif /* DEVICE_MS5837_H */
