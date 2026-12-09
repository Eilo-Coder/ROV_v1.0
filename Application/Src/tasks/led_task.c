/**
  * @file    led_task.c
  * @brief   运行状态指示（心跳 / 告警）
  * @note    入口函数 LedTaskFunction 由 CubeMX 在 MX_FREERTOS_Init() 中以 osThreadNew 创建，
  *          函数名必须与 .ioc 的 Entry Function 逐字一致（As external 约定）。
  *          队列由 CubeMX 统一创建，本任务只使用句柄，严禁再次 osMessageQueueNew。
  *
  *          ------------------------------------------------------------------
  *          一、灯语：四个灯的图案各自独立
  *          ------------------------------------------------------------------
  *
  *            灯      含义        表现
  *            ----    ----------  ------------------------------------------
  *            绿      系统状态    4 闪 = 启动中 / 1 闪 = 已初始化未解锁 / 常亮 = 已解锁运行
  *            红      传感器      灭 = 正常 / 2 闪 = IMU 未就绪 / 4 闪 = 压力计失联
  *            蓝      通信链路    4 闪 = 都不通 / 1 闪 = 只有一路通 / 常亮 = 两路都通
  *            电池    电池电压    常亮 = 正常 / 2 闪 = 欠压 / 4 闪 = 严重欠压 / 灭 = 读不到电压
  *
  *          **灯语原则：正常态一律不闪（常亮或常灭），只有异常才闪。**
  *          机器一切正常时四盏灯一盏都不闪，完全安静；一旦有灯开始闪，就说明出事了。
  *          原因：人眼数脉冲需要专注在一盏灯上，多盏灯同时闪、节奏还不同时根本数不清。
  *          所以"已解锁运行"用常亮而不是 2 闪——它是最终正常态，必须让整机安静下来。
  *          唯一保留的正常态闪烁是绿灯"1 闪 = 已初始化未解锁"，因为"等你解锁"本来
  *          就是需要人注意的状态。
  *
  *          ------------------------------------------------------------------
  *          二、分时轮播：任意时刻最多一盏灯在闪
  *          ------------------------------------------------------------------
  *
  *          一盏灯播完自己的**完整图案**（一整帧 LED_FRAME_MS），再轮到下一盏，
  *          顺序固定为 绿 → 红 → 蓝 → 电池。这样脉冲**不可能重叠**，眼睛永远只需要
  *          数一盏灯。
  *
  *          ⚠️ "图案各自独立"不等于"可以同时读"：
  *          常亮 / 常灭是**静态**状态，不参与轮播、全程保持；只有 1/2/4 闪才占用
  *          轮播时间片。所以你能同时看到的只有静态灯，闪烁灯永远是排队一个一个来。
  *
  *          轮播一圈的时长 = 正在闪的灯数 × LED_FRAME_MS。当前三个异常同时存在时
  *          （绿 4 闪 + 红 2 闪 + 蓝 4 闪）是 3 × 2 s = 6 s；全部正常时一盏都不闪，0 s。
  *          代价：某个新异常出现后，最坏要等一整圈（最多 4 × 2 s = 8 s）才轮到它显示。
  *
  *          ------------------------------------------------------------------
  *          三、术语与实现
  *          ------------------------------------------------------------------
  *
  *          三个词不要混用（代码注释里容易写岔）：
  *            - 时间片 slot ：任务周期 PERIOD_LED_MS = 25 ms，一帧切成 80 片。
  *            - 帧    frame ：LED_FRAME_MS = 2 s，**一盏灯**播完自己完整图案的时长。
  *                            slot 属于帧，Led_PickNext() 换灯发生在帧边界。
  *            - 一圈  round ：所有"正在闪"的灯各播完一帧，合起来叫一圈。
  *
  *          闪烁是"时间片 + 帧内相位"实现的，**全程非阻塞**：任务固定 25 ms 醒一次，
  *          把一帧切成若干时间片，pattern 用 (亮片数, 灭片数, 次数) 描述，
  *          Led_PatternOn() 直接算出当前片该亮还是灭。
  *          不需要额外的守护线程、信号量或软件定时器。
  *
  *          节奏刻意做成"短脉冲 + 长间隔"而不是方波：频率低、占空比小，看起来像心跳。
  *          早先按原工程 easyblink 的 (4,125,250) 实现是 4 Hz、50% 占空比，
  *          三个灯同时闪的时候非常晃眼，所以整体放慢到 2 s 一帧、占空比降到 30% 左右。
  *          脉冲次数没变，所以灯语含义不变。所有节奏参数都在 app_config.h 里，可直接调。
  *
  *          本任务只写 PE2/PE3/PE4/PD11 四个 GPIO，不碰任何 PWM、队列创建或外设配置，
  *          对其它设备零影响。
  */
#include "led_task.h"
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "app_config.h"
#include "app_queues.h"
#include "app_types.h"
#include "app_rov.h"
#include "bsp_gpio.h"
#include "bsp_adc.h"
#include "Remote_Control.h"
#include "MiniPC.h"

/* -------------------------------------------------------------------------- */
/* 时间片                                                                      */
/* -------------------------------------------------------------------------- */

/* 时间片 = 任务周期。任务每 25 ms 醒一次，醒来只干一件事：算这一片四盏灯各自该亮
   还是灭，然后立刻睡回去。所以本任务全程非阻塞，不占用 CPU 等闪烁。 */
#define LED_SLOT_MS         PERIOD_LED_MS                 /* 一个时间片 = 任务周期 */
#define LED_FRAME_SLOTS     (LED_FRAME_MS / LED_SLOT_MS)  /* 一帧里的时间片数（2000/25 = 80） */
#define LED_MS_TO_SLOTS(ms) ((uint8_t)((ms) / LED_SLOT_MS))

/* 在 app_config.h 里调参出错时，这里会立刻报错，而不是悄悄把节奏算错。
   这几条是"时间片不能整除"——会丢相位，脉冲宽度变成非整数片；
   下面那几条是"图案放不进一帧"——后面的脉冲会被帧尾截掉，灯语就错了。 */
_Static_assert((PERIOD_LED_MS != 0U) && ((LED_FRAME_MS % PERIOD_LED_MS) == 0U),
               "PERIOD_LED_MS 必须整除 LED_FRAME_MS，否则一帧不完整");
_Static_assert((LED_FRAME_MS / PERIOD_LED_MS) <= 255U,
               "一帧的时间片数必须能放进 uint8_t");

_Static_assert((LED_PULSE_1_ON_MS  % PERIOD_LED_MS) == 0U, "1 闪的亮时间必须能被时间片整除");
_Static_assert((LED_PULSE_1_GAP_MS % PERIOD_LED_MS) == 0U, "1 闪的灭时间必须能被时间片整除");
_Static_assert((LED_PULSE_2_ON_MS  % PERIOD_LED_MS) == 0U, "2 闪的亮时间必须能被时间片整除");
_Static_assert((LED_PULSE_2_GAP_MS % PERIOD_LED_MS) == 0U, "2 闪的灭时间必须能被时间片整除");
_Static_assert((LED_PULSE_4_ON_MS  % PERIOD_LED_MS) == 0U, "4 闪的亮时间必须能被时间片整除");
_Static_assert((LED_PULSE_4_GAP_MS % PERIOD_LED_MS) == 0U, "4 闪的灭时间必须能被时间片整除");

/* (亮 + 灭) × 次数 超过一帧的话，后面的脉冲会被帧尾截掉，灯语就错了 */
_Static_assert((LED_PULSE_1_ON_MS + LED_PULSE_1_GAP_MS) * 1U <= LED_FRAME_MS, "1 闪放不进一帧");
_Static_assert((LED_PULSE_2_ON_MS + LED_PULSE_2_GAP_MS) * 2U <= LED_FRAME_MS, "2 闪放不进一帧");
_Static_assert((LED_PULSE_4_ON_MS + LED_PULSE_4_GAP_MS) * 4U <= LED_FRAME_MS, "4 闪放不进一帧");

/* -------------------------------------------------------------------------- */
/* 闪烁图案                                                                    */
/* -------------------------------------------------------------------------- */

/**
  * @brief 一帧内的闪烁图案。
  * @note  on/off 单位是时间片；times 是本帧内闪几次，闪完剩下的时间片保持熄灭。
  *        三种特殊形态：
  *          times = 0                → 整帧常灭（on/off 无意义）
  *          off = 0、on = 整帧、times = 1 → 整帧常亮
  *          其余                      → 真正的闪烁（1 / 2 / 4 闪）
  *        常亮和常灭由 Led_IsBlinking() 判为"静态"，不参与轮播。
  */
typedef struct
{
    uint8_t on;     /* 每次点亮占几个时间片 */
    uint8_t off;    /* 每次熄灭占几个时间片 */
    uint8_t times;  /* 本帧闪几次；0 = 整帧常灭 */
} LedPattern_t;

/* 图案是编译期常量，展开后只是 3 个字节的结构体初值，不占运行时内存。 */
#define LED_PAT_OFF    { 0U,                                 0U,                                  0U }  /* 灭   */
#define LED_PAT_SOLID  { LED_MS_TO_SLOTS(LED_FRAME_MS),      0U,                                  1U }  /* 常亮 */
#define LED_PAT_1      { LED_MS_TO_SLOTS(LED_PULSE_1_ON_MS), LED_MS_TO_SLOTS(LED_PULSE_1_GAP_MS), 1U }  /* 1 闪 */
#define LED_PAT_2      { LED_MS_TO_SLOTS(LED_PULSE_2_ON_MS), LED_MS_TO_SLOTS(LED_PULSE_2_GAP_MS), 2U }  /* 2 闪 */
#define LED_PAT_4      { LED_MS_TO_SLOTS(LED_PULSE_4_ON_MS), LED_MS_TO_SLOTS(LED_PULSE_4_GAP_MS), 4U }  /* 4 闪 */

/**
  * @brief  算某个时间片上这个图案是亮还是灭。
  * @param  p    图案
  * @param  slot 帧内时间片序号，0 ~ LED_FRAME_SLOTS-1
  * @retval 1 = 亮，0 = 灭
  * @note   纯函数、无状态：同一个 (图案, slot) 永远得到同一个结果。
  *         所以轮播换灯时不需要"保存上一盏播到哪"，新灯直接从 slot = 0 开始播完整图案。
  */
static uint8_t Led_PatternOn(const LedPattern_t *p, uint16_t slot)
{
    uint16_t cycle;

    if (p->times == 0U)
    {
        return 0U;
    }

    cycle = (uint16_t)p->on + (uint16_t)p->off;
    if (cycle == 0U)
    {
        return 0U;                       /* 防御：on 和 off 同时为 0 */
    }

    if ((slot / cycle) >= (uint16_t)p->times)
    {
        return 0U;                       /* 本帧已经闪完了 */
    }

    return ((slot % cycle) < (uint16_t)p->on) ? 1U : 0U;
}

/* -------------------------------------------------------------------------- */
/* 分时轮播                                                                    */
/* -------------------------------------------------------------------------- */

/**
  * @brief 四盏灯的固定轮播顺序。
  * @note  绿灯打头（系统状态最该先看），之后是红（传感器）、蓝（链路）、电池灯。
  *        顺序固定、不随状态变，眼睛容易建立预期。
  *        下标同时也是 pat[] / on[] 数组的下标，所以任务主循环里到处用 LED_IDX_xxx 取值。
  */
typedef enum
{
    LED_IDX_GREEN = 0,
    LED_IDX_RED,
    LED_IDX_BLUE,
    LED_IDX_BAT,
    LED_IDX_COUNT          /* 兼作"当前没有灯在闪"的哨兵值 */
} LedIdx_e;

/**
  * @brief  这个图案需不需要占用轮播时间片。
  * @retval 1 = 需要（1/2/4 闪）；0 = 不需要（常灭或常亮）
  * @note   常亮和常灭是**静态**状态，不参与轮播、全程保持——否则"常亮"会看起来在闪，
  *         那就失去"正常态不闪"的意义了。
  *         判据是 off != 0：常灭 times = 0，常亮 off = 0，两者都落在"不闪"这一侧。
  */
static uint8_t Led_IsBlinking(const LedPattern_t *p)
{
    return (uint8_t)((p->times != 0U) && (p->off != 0U));
}

/**
  * @brief  静态图案（常亮 / 常灭）此刻该输出什么。
  * @retval 1 = 亮，0 = 灭
  * @note   只对 Led_IsBlinking() == 0 的图案调用，所以这里不用再考虑闪烁的情况。
  */
static uint8_t Led_StaticOn(const LedPattern_t *p)
{
    if (p->times == 0U)
    {
        return 0U;                       /* 常灭 */
    }

    return (p->off == 0U) ? 1U : 0U;     /* 常亮 */
}

/**
  * @brief  按固定顺序挑下一盏"正在闪"的灯。
  * @param  pat  四盏灯当前的图案，下标即 LedIdx_e
  * @param  last 上一帧轮到的那盏灯
  * @retval 下一帧该轮到哪盏；一盏都不闪时返回 LED_IDX_COUNT
  * @note   从 last 的下一盏开始往后扫，扫到正在闪的就返回它；扫完一整圈都没有
  *         就返回哨兵值。这样闪烁灯之间的顺序恒为 绿 → 红 → 蓝 → 电池 → 绿 …，
  *         而且**自动跳过已经恢复正常的灯**——它不占时间片，这一帧直接轮到下一盏。
  */
static uint8_t Led_PickNext(const LedPattern_t *pat, uint8_t last)
{
    uint8_t i;
    uint8_t idx;

    for (i = 0U; i < (uint8_t)LED_IDX_COUNT; i++)
    {
        idx = (uint8_t)((last + 1U + i) % (uint8_t)LED_IDX_COUNT);
        if (Led_IsBlinking(&pat[idx]) != 0U)
        {
            return idx;
        }
    }

    return (uint8_t)LED_IDX_COUNT;       /* 没有灯需要闪 */
}

/* -------------------------------------------------------------------------- */
/* 状态采集                                                                    */
/* -------------------------------------------------------------------------- */

/** 一轮判断要用到的全部输入。 */
typedef struct
{
    uint16_t mode;         /* RovControl_t.Mode：RovStart 等控制模式位 */
    uint16_t status;       /* 全局 Status 位：RovInit / ImuInit / LowQuantity ... */
    uint8_t  imu_bad;      /* 1 = IMU 未就绪或正在初始化 */
    uint8_t  pressure_bad; /* 1 = 压力计链路异常 */
    uint8_t  sbus_ok;      /* 1 = SBUS 遥控在线 */
    uint8_t  minipc_ok;    /* 1 = 上位机（鲁班猫）在线 */
    float    vbat;         /* 电池电压（V） */
} LedState_t;

/**
  * @brief  采集一轮判断所需的全部输入。
  * @note   队列是 1 深邮箱，peek 失败（上游任务还没发过）时**沿用上一次的值**，
  *         初值全 0，所以上游任务还是 TODO 时不会误报，也不会把灯卡死。
  *
  *         链路状态刻意读设备层的权威值，而不是队列快照：
  *           - SbusMessageQueue 只在收到合法帧时才发布，**失联后不会刷新**，
  *             拿它的 Connect 会永远停在 1；remote_control.ConnectState 才有超时判定。
  *           - MiniPC_GetCtrl()->linked 由 MiniPC_Data_Check 的调用次数计时维护，
  *             是唯一会随失联变 0 的地方。
  */
static void Led_ReadState(LedState_t *s)
{
    /* static：任务栈只有 512 字节，52 + 16 字节的快照放栈上偏紧；
       本任务单实例、不可重入，static 安全。 */
    static RovControl_t  ctrl = {0};
    static PressureMsg_t prs  = {0};
    uint8_t warning;

    (void)xQueuePeek(RovControlQueueHandle,      &ctrl, 0);
    (void)xQueuePeek(PressureMessageQueueHandle, &prs,  0);

    s->mode   = ctrl.Mode;
    s->status = App_RovGetStatus();

    /* Warning 是整字节赋值（App_RovSetWarning 不是按位或），必须整体读 */
    App_RovLock();
    warning = App_RovGet()->Warning;
    App_RovUnlock();

    /* 压力计：connect_sta 非 0 表示数据链路异常（原工程 MoveTask 就是这么判的） */
    s->pressure_bad = ((prs.connect_sta != 0U) || ((warning & PressrueDisconnect) != 0U)) ? 1U : 0U;
    s->imu_bad      = (((s->status & ImuInit) == 0U) || ((warning & ImuIniting) != 0U)) ? 1U : 0U;
    s->sbus_ok      = ((remote_control.ConnectState != 0U) && ((warning & RemoteDisconnect) == 0U)) ? 1U : 0U;
    s->minipc_ok    = (MiniPC_GetCtrl()->linked != 0U) ? 1U : 0U;
    s->vbat         = BSP_ADC_GetBatteryVoltage();
}

/* -------------------------------------------------------------------------- */
/* 图案选择                                                                    */
/* -------------------------------------------------------------------------- */

/**
  * @brief  按当前状态给四个灯各选一个图案。
  * @param  s   采集到的状态
  * @param  pat 输出数组，下标即 LedIdx_e（GREEN / RED / BLUE / BAT）
  * @note   绿灯的"已解锁"必须读 Mode 而不是 Status —— 原工程 LedTask 写的是
  *         `RovStatus & RovStart`，而 RovStart(1) 与 StatusType_e 的 RovInit(1)
  *         数值相同、读的又是 Status 字段，导致那个 else if 永远进不去。
  *         这里分开读：Mode 管解锁，Status 管初始化。
  */
static void Led_SelectPatterns(const LedState_t *s, LedPattern_t *pat)
{
    const LedPattern_t pat_off   = LED_PAT_OFF;
    const LedPattern_t pat_solid = LED_PAT_SOLID;
    const LedPattern_t pat_1     = LED_PAT_1;
    const LedPattern_t pat_2     = LED_PAT_2;
    const LedPattern_t pat_4     = LED_PAT_4;
    uint8_t links;

    /* 绿：系统状态。只有"启动中"和"等解锁"才闪，"已解锁运行"是最终正常态 → 常亮，
       这样整机正常时四盏灯一盏都不闪。 */
    if ((s->mode & RovStart) != 0U)
    {
        pat[LED_IDX_GREEN] = pat_solid;      /* 已解锁运行（正常态，不闪） */
    }
    else if ((s->status & RovInit) != 0U)
    {
        pat[LED_IDX_GREEN] = pat_1;          /* 已初始化，等你解锁 */
    }
    else
    {
        pat[LED_IDX_GREEN] = pat_4;          /* 启动中 */
    }

    /* 红：传感器。压力计失联比 IMU 未就绪严重，优先显示 */
    if (s->pressure_bad != 0U)
    {
        pat[LED_IDX_RED] = pat_4;
    }
    else if (s->imu_bad != 0U)
    {
        pat[LED_IDX_RED] = pat_2;
    }
    else
    {
        pat[LED_IDX_RED] = pat_off;
    }

    /* 蓝：通信链路，两路都通才常亮 */
    links = (uint8_t)(s->sbus_ok + s->minipc_ok);
    if (links >= 2U)
    {
        pat[LED_IDX_BLUE] = pat_solid;
    }
    else if (links == 1U)
    {
        pat[LED_IDX_BLUE] = pat_1;
    }
    else
    {
        pat[LED_IDX_BLUE] = pat_4;
    }

    /* 电池灯：电压读不到就熄灭，不误报欠压 */
    if (s->vbat < LED_BAT_SENSE_MIN_V)
    {
        pat[LED_IDX_BAT] = pat_off;
    }
    else if ((s->vbat < LED_BAT_CRIT_V) || ((s->status & LowQuantity) != 0U))
    {
        pat[LED_IDX_BAT] = pat_4;
    }
    else if (s->vbat < LED_BAT_LOW_V)
    {
        pat[LED_IDX_BAT] = pat_2;
    }
    else
    {
        pat[LED_IDX_BAT] = pat_solid;
    }
}

/* -------------------------------------------------------------------------- */
/* 任务入口                                                                    */
/* -------------------------------------------------------------------------- */

void LedTaskFunction(void *argument)
{
    (void)argument;
    uint32_t tick = osKernelGetTickCount();
    uint16_t slot = 0U;                        /* 帧内时间片序号，0 ~ LED_FRAME_SLOTS-1 */
    uint8_t  active = (uint8_t)LED_IDX_COUNT;  /* 本帧轮到哪盏灯；哨兵 = 一盏都不闪 */
    uint8_t  last = (uint8_t)LED_IDX_BAT;      /* 上一帧轮到哪盏；初值让首帧从绿灯开始 */
    LedState_t   st;
    LedPattern_t pat[LED_IDX_COUNT];           /* 四盏灯当前的图案，下标即 LedIdx_e */
    uint8_t      on[LED_IDX_COUNT];            /* 四盏灯本片该输出什么，下标同上 */
    uint8_t      i;

    for (;;)
    {
        /* 状态和图案**每片都重算**，所以状态一变立刻生效，不用等一帧播完。
           但被轮播的灯要等轮到它才会把新图案播出来——这是"只看一盏灯"的代价。 */
        Led_ReadState(&st);
        Led_SelectPatterns(&st, pat);

        /* 帧边界才换灯。一帧内 active 不变，所以这盏灯能播完**完整**图案，
           而其它闪烁灯在本帧全程熄灭 —— 任意时刻最多一盏灯在闪，脉冲不可能重叠。
           常亮 / 常灭的灯不参与轮播，全程保持自己的静态值。 */
        if (slot == 0U)
        {
            active = Led_PickNext(pat, last);
            /* 挑不到灯（全静态）时把 last 复位成电池灯，这样下次有灯开始闪时
               仍然从绿灯打头，顺序不会因为中间空闲过而错位。 */
            last = (active != (uint8_t)LED_IDX_COUNT) ? active : (uint8_t)LED_IDX_BAT;
        }

        for (i = 0U; i < (uint8_t)LED_IDX_COUNT; i++)
        {
            if (i == active)
            {
                on[i] = Led_PatternOn(&pat[i], slot);   /* 轮到的灯：播完整图案 */
            }
            else if (Led_IsBlinking(&pat[i]) != 0U)
            {
                on[i] = 0U;                            /* 其它闪烁灯：本帧让位 */
            }
            else
            {
                on[i] = Led_StaticOn(&pat[i]);          /* 常亮 / 常灭：不受轮播影响 */
            }
        }

        /* BSP_LED_Set 的参数顺序是 (红, 绿, 蓝)，三个都是低电平点亮；
           注意参数顺序和 pat[] / on[] 的下标顺序（绿红蓝电池）不一样，别写反。 */
        BSP_LED_Set(on[LED_IDX_RED], on[LED_IDX_GREEN], on[LED_IDX_BLUE]);
        BSP_LED_Bat(on[LED_IDX_BAT]);

        slot++;
        if (slot >= LED_FRAME_SLOTS)
        {
            slot = 0U;                                 /* 一帧播完，下一片开头换灯 */
        }

        /* 用绝对时刻而不是相对延时：任务醒得晚了也不会累积漂移，帧长始终是精确的 2 s */
        tick += PERIOD_LED_MS;
        osDelayUntil(tick);
    }
}
