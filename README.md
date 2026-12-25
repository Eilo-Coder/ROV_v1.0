# ROV_v1.0

> 基于 STM32F405 + FreeRTOS 的水下机器人（ROV）主控固件。

本工程是 ROV 控制程序的重构版本：把业务逻辑、可复用组件和板级驱动拆成三层，用 FreeRTOS 任务承载全部实时链路。上电后完成 IMU 校准，通过遥控器或上位机取得控制指令，经四轴 PID 与八推进器混控输出 DShot 信号，同时把姿态、深度、电压等状态回传给地面站和上位机。

---

## 目录

- [主要特性](#主要特性)
- [硬件平台](#硬件平台)
- [技术栈](#技术栈)
- [代码架构](#代码架构)
- [任务一览](#任务一览)
- [数据流](#数据流)
- [快速开始](#快速开始)
- [配置入口](#配置入口)
- [通信链路](#通信链路)
- [文档](#文档)
- [注意事项](#注意事项)

---

## 主要特性

- **三源控制仲裁**：SBUS 遥控器 > ANO 地面站 > 上位机（MiniPC）。切换控制源、故障恢复或超时后需要重新回中。详见[停更与推进器排查](docs/停更与推进器排查.md)。
- **四轴闭环控制**：深度、俯仰、横滚、航向四个 PID；深度环额外提供二维模糊 PID（Mamdani 推理 + 重心法解模糊），默认使用普通 PID。模糊环通过 USE_FUZZY_DEPTH 编译开关选择，详见[运动控制实机验收](docs/运动控制实机验收.md)。
- **八推进器混控**：`WBROVTYPEXE` 布局混控矩阵，输出经电压补偿、近水面衰减、分轴缩放和分组限幅后编码为 DShot 帧，由 TIM1/TIM3 + DMA 发送。
- **姿态与深度解算**：BMI088 六轴采样（开机零偏校准 + 在线零偏跟踪 + 静止冻结 yaw），互补滤波输出 roll/pitch/yaw；MS5837 软件 I2C 采集深度与水温，带 PROM CRC4 校验。
- **链路与遥测**：USART3 接 SBUS，USART6 与上位机共用并旁路 ANO 帧；每 50 ms 向 GST 回传 42 字节的 0xD1 遥测帧。详见[定深与 GST 验收](docs/定深与GST验收.md)。
- **状态指示**：四路灯语（系统 / 传感器 / 链路 / 电池），分时轮播保证任意时刻最多一盏灯在闪，正常态一律不闪。
- **编译期数据契约**：全部跨任务消息结构体用 `_Static_assert` 锁定大小，与 CubeMX 队列 Item Size 逐一校验，改字段会立即编译报错。

---

## 硬件平台

| 项目 | 规格 |
| --- | --- |
| MCU | STM32F405VGTx，LQFP100，ARM Cortex-M4F @ 168 MHz |
| 存储 | 1 MB Flash，128 KB SRAM，64 KB CCMRAM |
| IMU | BMI088（加速度计 + 陀螺仪），SPI1，Mode 3 / 5.25 MHz |
| 深度计 | MS5837-30BA，软件 I2C（PB10=SCL / PB11=SDA） |
| 推进器 | 8 路 DShot 电调，TIM1_CH1~4 + TIM3_CH1~4 |
| 遥控 | SBUS（USART3）、ANO 地面站帧（USART6 旁路） |
| 上位机 | MiniPC / 鲁班猫，USART6 |
| 网络 | W5500（SPI2，Mode 0 / 2.625 MHz），收发调度任务已就位 |
| 其它 | 6 路舵机 PWM、2 路探照灯、电池电压 ADC（7 通道）、CAN1、4 路状态灯 |

芯片时钟与外设 initialization 由 `ROV_v1.0.ioc` 描述，引脚定义集中在 `BSP/Inc/bsp_gpio.h`。

---

## 技术栈

| 层次 | 选型 |
| --- | --- |
| 语言 | C11（GNU 扩展） |
| 硬件抽象 | STM32 HAL / LL，STM32CubeMX 生成 |
| 实时系统 | FreeRTOS，CMSIS-RTOS v2 接口 |
| 构建 | CMake ≥ 3.22 + Ninja + GNU Arm Embedded Toolchain |
| 数学 | 标准数学库 `m`；CMSIS-DSP 仅用于矩阵类型别名，相关算法尚未接入构建 |
| 调试 | OpenOCD + CMSIS-DAP（SWD，500 kHz） |
| 索引 | `build/Debug/compile_commands.json`（供 clangd 使用） |

CubeMX 生成目录（`Core/`、`Drivers/`、`Middlewares/`、`USB_DEVICE/`）保持只读；业务代码全部位于 `Application/`、`BSP/`、`Components/`。

---

## 代码架构

```mermaid
graph TD
    A["Application/<br/>13 个 FreeRTOS 任务 · 业务编排"] --> B["Components/<br/>Algorithm 算法 + Device 设备"]
    B --> C["BSP/<br/>板级驱动 · 唯一允许碰 HAL 的层"]
    C --> D["Core / Drivers / Middlewares<br/>CubeMX 生成 · 只读"]
```

```
ROV_v1.0/
├── Application/
│   ├── Inc/
│   │   ├── app_config.h       任务周期、限幅、功能开关、整定参数
│   │   ├── app_types.h        消息结构体 + 模式/状态/告警位定义
│   │   ├── app_queues.h       队列与互斥锁句柄声明
│   │   ├── app_rov.h / app_init.h
│   │   └── tasks/             13 个任务头文件
│   └── Src/
│       ├── app_init.c / app_rov.c
│       └── tasks/             13 个任务实现
├── BSP/
│   ├── Inc|Src/               gpio / adc / pwm / spi / uart / can / dwt / soft_i2c / dshot
├── Components/
│   ├── Algorithm/             PID / FuzzyPID / LPF / Attitude / RLS / CRC / Quaternion / Kalman
│   └── Device/                BMI088 / MS5837 / Remote_Control / MiniPC / AnoDT / Servo
├── Core, Drivers, Middlewares, USB_DEVICE/   CubeMX 生成，禁止手改
├── docs/                      框架说明、状态灯时序说明
├── CMakeLists.txt, CMakePresets.json
├── ROV_v1.0.ioc               CubeMX 工程源文件
└── openocd_*.cfg              OpenOCD 调试配置
```

**三条硬规则**

1. 依赖单向：上层可 include 下层，下层绝不 include 上层。
2. HAL 只出现在 BSP；DMA / 中断回调也由 BSP 实现。
3. 改外设改 `.ioc` 重新生成；引脚和参数收敛到 `bsp_gpio.h` 与 `app_config.h`，不手改生成文件。

---

## 任务一览

任务由 CubeMX 的 `MX_FREERTOS_Init()` 统一创建，入口函数名必须与 `.ioc` 的 Entry Function 一致。周期来自 `app_config.h`。

| 任务 | 入口函数 | 优先级¹ | 栈² | 周期 | 职责 |
| --- | --- | ---: | ---: | ---: | --- |
| ImuTask | `ImuTaskFunction` | 48 | 512 | 2 ms | BMI088 采样、零偏校准、姿态解算 |
| PressureTask | `PressureTaskFunction` | 46 | 256 | 20 ms | MS5837 深度与温度采集 |
| MoveTask | `MoveTaskFunction` | 51 | 1024 | 5 ms 计算，1 ms 刷新 | 四轴 PID、八推混控、DShot 输出 |
| ControlTask | `ControlTask_Function` | 31 | 2048 | 10 ms | 控制源仲裁，发布统一控制命令 |
| RemoteTask | `RemoteTaskFunction` | 25 | 512 | 10 ms | SBUS 遥控解析 |
| HostTask | `HostTaskFunction` | 41 | 2048 | 5 ms | 上位机链路，周期回传遥测 |
| ServoTask | `ServoTaskFunction` | 20 | 512 | 20 ms | 六路舵机输出 |
| LedTask | `LedTaskFunction` | 9 | 128 | 25 ms | 四路状态灯 |
| LedOutTask | `LedOutTaskFunction` | 27 | 128 | 10 ms | 探照灯 PWM |
| AnoReceiveTask | `AnoReceiveTaskFunction` | 41 | 1024 | 5 ms | ANO 遥控帧接收 |
| AnoWriteTask | `AnoWriteTaskFunction` | 29 | 256 | 5 ms | ANO 参数写入（当前空转） |
| AnoSendTask | `AnoSendTaskFunction` | 8 | 1024 | 100 ms | ANO 遥测组帧发送 |
| StartNetSendTask | `StartNetSendTaskFunction` | 26 | 512 | 5 ms | W5500 收发调度 |

> ¹ FreeRTOS 数值优先级，越大越高。　² 栈深度，单位 Word。

任务之间不互相调用，只通过队列传递数据。队列由 CubeMX 统一创建，采用「邮箱」语义：生产者 `xQueueOverwrite`，消费者 `xQueuePeek`，任务内不得再次 `osMessageQueueNew`。

---

## 数据流

```mermaid
flowchart LR
    S["SBUS / ANO / 上位机"] --> C["ControlTask<br/>源仲裁"]
    I["BMI088 + MS5837"] --> M["MoveTask<br/>PID + 混控"]
    C --> M
    M --> D["DShot × 8<br/>推进器"]
    M --> R["RovStatus<br/>遥测快照"]
    R --> H["HostTask / AnoSendTask"]
    M --> L["LedTask / ServoTask"]
```

控制链路优先级：SBUS 遥控器 > ANO 遥控 > 上位机。上位机的「界面控制模式」与「手柄模式」在下位机走同一条路径——两种模式的指令都写入同一个 0xC1 帧。

---

## 快速开始

### 依赖

- CMake ≥ 3.22、Ninja
- GNU Arm Embedded Toolchain（`arm-none-eabi-gcc`）
- OpenOCD + CMSIS-DAP 调试器（仅烧录/调试时需要）

### 构建

```bash
cmake --preset Debug
cmake --build build/Debug
```

输出位于 `build/Debug/ROV_v1.0.elf`。`Release` 预设同理。

### 烧录

```bash
openocd -f openocd_dap.cfg -c "program build/Debug/ROV_v1.0.elf verify reset exit"
```

生成二进制与 HEX：

```bash
arm-none-eabi-objcopy -O binary build/Debug/ROV_v1.0.elf build/Debug/ROV_v1.0.bin
arm-none-eabi-objcopy -O ihex   build/Debug/ROV_v1.0.elf build/Debug/ROV_v1.0.hex
```

### 编译验证

调试构建通过时的内存占用：

```
RAM:      90248 B / 128 KB   (68.85%)
CCMRAM:       0 B /  64 KB   ( 0.00%)
FLASH:   102804 B /   1 MB   ( 9.80%)
```

---

## 配置入口

| 要改什么 | 改哪里 |
| --- | --- |
| 任务周期、控制限幅、PID/模糊 PID 参数、灯语节奏、IMU 滤波与校准阈值 | `Application/Inc/app_config.h` |
| 消息结构体与位定义 | `Application/Inc/app_types.h` |
| 引脚（片选 / 复位 / LED） | `BSP/Inc/bsp_gpio.h` |
| 推进器数量、混控矩阵、方向系数 | `Application/Src/tasks/move_task.c`、`BSP/Inc/bsp_dshot.h` |
| 外设与 FreeRTOS 任务创建 | `ROV_v1.0.ioc` → 重新生成 |

新增任务的步骤：在 `.ioc` 里 Add Task（Code Generation 选 **As external**）→ 生成代码 → 新建 `Application/Inc/tasks/xxx_task.h` 与 `Application/Src/tasks/xxx_task.c` → 在 `CMakeLists.txt` 的 `target_sources` 里加一行 → 编译。不需要改 `main.c`，也不需要手工 `osThreadNew`。

---

## 通信链路

| 链路 | 物理层 | 说明 |
| --- | --- | --- |
| SBUS 遥控 | USART3，DMA + IDLE | 16 通道，原始值 0~2047 |
| ANO 地面站 | USART6 旁路 | 接收 0x40 遥控 / 0xE0 命令，发送 0x03 姿态 / 0x05 深度 |
| 上位机 MiniPC | USART6，DMA + IDLE | 下行 0xC1 控制帧，上行 0xD1 遥测帧，默认 42 字节、周期 50 ms |
| W5500 | SPI2 | 网络收发队列已接入，收发调度由 `net_send_task.c` 承担 |

协议编解码在 `Components/Device/`（按系统 tick 检测指令新鲜度），任务层只负责取字节、投队列和发帧。

---

## 文档

- [`docs/代码框架说明.md`](docs/代码框架说明.md) — 三层规则、目录树、任务模板、BSP/Components 接口、换机型步骤
- [`docs/状态灯时序说明.md`](docs/状态灯时序说明.md) — 灯语定义与分时轮播仿真结果

---

## 注意事项

- **首次测试先断开推进器动力电源**，检查八路波形和停机保护。上位机手动轴默认比例为 1.20，闭环及其他控制源为 0.40，每路限制在 ±600。见[运动控制实机验收](docs/运动控制实机验收.md)。
- **IMU 校准期间不要移动机器**。校准失败时 `BMI088_Info.Offsets_Init` 保持 `false`，上层可据此判断数据可信度。
- **PID 参数按角度制标定**。修改角度单位或传感器量程前必须重新整定。
- 深度为「相对水面」值，默认用水面稳定样本设零。水下复位时可能丢失零点，可提前配置实测水面绝对压力。
- 当前 `AnoWriteTask` 为空转，参数在线修改与掉电保存不在实现范围内；`net_send_task.c`、`host_task.c`、`led_task.c` 仍有 TODO 项。
- 本项目暂未指定开源许可证。
