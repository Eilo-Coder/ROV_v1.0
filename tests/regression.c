#include <stdio.h>
#include <setjmp.h>
#include <string.h>
#include "MiniPC.h"
#include "Remote_Control.h"
#include "bsp_uart.h"
#include "PID.h"
#include "move_safety.h"
#include "../Application/Src/tasks/control_task.c"
#include "../Application/Src/tasks/ano_receive_task.c"

Attitude_Info_TypeDef Attitude_Info;
volatile RovHealth_t g_rov_health;
osMessageQueueId_t SbusMessageQueueHandle, AnoRemoteRxQueueHandle, PressureMessageQueueHandle, RovControlQueueHandle;
void App_RovSetStatus(uint16_t s) { (void)s; }
void App_RovResetStatus(uint16_t s) { (void)s; }
#include "../BSP/Src/bsp_dshot.c"
#include "../Application/Src/tasks/move_task.c"
#define pdTRUE 1
int xQueueReceive(void *q,void *dst,int timeout) { (void)q;(void)dst;(void)timeout;return 0; }
#include "../Application/Src/tasks/host_task.c"
BMI088_Info_Typedef BMI088_Info;
osMessageQueueId_t netAnoTxQueueHandle;

static int failures;
#define CHECK(x) do { if (!(x)) { printf("FAIL line %d: %s\n", __LINE__, #x); failures++; } } while (0)
static uint8_t stream[512];
static unsigned count;
uint32_t now;
void BSP_UART_RegisterRx(BSP_UartPort_e p) { (void)p; }
static uint8_t transmitted[128];
static unsigned tx_len;
uint8_t BSP_UART_Send(BSP_UartPort_e p, const uint8_t *b, uint16_t n)
{ (void)p; if(n>sizeof transmitted) return 0; memcpy(transmitted,b,n); tx_len=n; return 1; }
uint16_t BSP_UART_Read(BSP_UartPort_e p, uint8_t *dst, uint16_t cap)
{
    (void)p;
    if (cap > count) cap = count;
    memcpy(dst, stream, cap);
    count -= cap;
    memmove(stream, stream + cap, count);
    return cap;
}
static void push(const uint8_t *data, unsigned n)
{
    memcpy(stream + count, data, n);
    count += n;
}
static void test_host(void)
{
    uint8_t c1[17] = {0x7f,0xf7,1,0xc1,11,255};
    c1[16] = 255;
    uint8_t aux[21] = {0x7f,0xf7,6,0xc4,15};
    aux[10] = 59; aux[11] = 156; aux[20] = 0x26;
    MiniPC_UART_Init();
    MiniPC_Telemetry_t t = {.depth_m=0.10f, .temp_c=16.5f};
    CHECK(MiniPC_SendAck(&t));
    CHECK(tx_len == 42 && transmitted[4]==36 && transmitted[5]==10);
    CHECK(MINIPC_ACK_PERIOD_MS==50);
    t=(MiniPC_Telemetry_t){.depth_m=1.23f,.temp_c=16,.pitch_deg=1,.roll_deg=-2,
        .yaw_deg=90,.accel={0,0,9.8125f},.servo={-10,0,10,20},.led={30,40},.voltage=25.2f};
    const uint8_t ref[]={0x7f,0xf7,1,0xd1,0x24,0x7b,0,0,0,0,0,0x80,0x3f,0,0,0,0xc0,
        0,0,0xb4,0x42,0,0,0,0,0,0,0,0,0,0,0x1d,0x41,0xf6,0,10,20,30,40,16,252,0x20};
    CHECK(MiniPC_SendAck(&t) && tx_len==sizeof ref && !memcmp(transmitted,ref,sizeof ref));
    t.depth_m=8.0f;
    CHECK(MiniPC_SendAck(&t) && transmitted[5]==0x20 && transmitted[6]==3);
    t.depth_m=NAN;
    CHECK(MiniPC_SendAck(&t) && !transmitted[5] && !transmitted[6]);
    now = UINT32_MAX - 200U;
    push(c1, 9);
    CHECK(!MiniPC_Data_Check());
    push(c1+9, 8);
    CHECK(MiniPC_Data_Check() && MiniPC_GetCtrl()->forward > 0);
    c1[16] ^= 1;
    push(c1,17);
    CHECK(!MiniPC_Data_Check());
    c1[16] ^= 1;
    now += 501U;
    push(aux, 21);
    CHECK(!MiniPC_Data_Check() && MiniPC_GetCtrl()->linked);
    CHECK(MiniPC_GetCtrl()->forward == 0);
    CHECK(MiniPC_GetCtrl()->light == 150);
    c1[5] = c1[16] = 0;
    push(c1, 17);
    CHECK(MiniPC_Data_Check() && MiniPC_GetCtrl()->forward == 0);
    for (int i = 0; i < 14; i++) push(c1, 17);
    CHECK(MiniPC_Data_Check() && count == 0);
    count = 0;
    now += 2100;
    MiniPC_Data_Check();
    CHECK(!MiniPC_GetCtrl()->linked);
}
static void test_remote(void)
{
    uint8_t packet[25] = {15};
    memset(packet+1, 0x55, 22);
    Remote_UART_Init();
    push(packet, 25);
    CHECK(Remote_Data_Check() && remote_control.ConnectState);
    packet[23] = 8;
    push(packet, 25);
    CHECK(!Remote_Data_Check() && !remote_control.ConnectState);
}
static void test_output(void)
{
    starts = 0;
    DMA_HandleTypeDef dma[8] = {0};
    for (int i=0; i<8; i++) {
        TIM_HandleTypeDef *timer = i < 4 ? &htim1 : &htim3;
        timer->hdma[i%4] = &dma[i];
        dma[i].Parent = timer;
        dma[i].State = HAL_DMA_STATE_READY;
    }
    BSP_DShot_Init(BSP_DSHOT150);
    BSP_DShot_Refresh();
    CHECK(starts == 8 && g_dbg_dshot_last[0] == 0);
    for (int i=0; i<8; ++i) {
        CHECK(g_dbg_dshot_last[i] == 0U);
        for (int k=0; k<18; ++k) CHECK(BSP_DShot_DmaBuf[i][k] == (k<16 ? 30 : 0));
    }
    for (unsigned v=0; v<=2047; ++v) {
        unsigned p = BSP_DShot_BuildPacket(v);
        unsigned x = v << 1;
        CHECK((p >> 4) == x && (p & 15U) == ((x ^ (x>>4) ^ (x>>8)) & 15U));
    }
    int16_t v[8] = {5,-5,0};
    BSP_DShot_Write(v);
    CHECK(v[0] == -1 && g_dbg_dshot_last[0] == 1049);
    CHECK(v[1] == 1 && g_dbg_dshot_last[1] == 49);
    CHECK(g_dbg_dshot_last[2] == 0);
    for (int i=0; i<80; i++) {
        v[0] = 999; v[1] = -999;
        BSP_DShot_Write(v);
    }
    CHECK(g_dbg_dshot_last[0] > 2000 && g_dbg_dshot_last[1] > 1000);
    memset(v, 0, sizeof(v));
    BSP_DShot_Write(v);
    CHECK(g_dbg_dshot_last[0] == 0 && g_dbg_dshot_last[1] == 0);
    dma[0].XferCpltCallback(&dma[0]);
    CHECK(g_dbg_dshot_done_count == 1 && !(htim1.Instance->DIER & TIM_DMA_CC1));
    v[0] = 100;
    dma[7].State = 0;
    htim1.Instance->DIER = htim3.Instance->DIER = 0;
    BSP_DShot_Write(v);
    CHECK(!htim1.Instance->DIER && !htim3.Instance->DIER);
    dma[7].State = HAL_DMA_STATE_READY;
    dma[1].XferErrorCallback(&dma[1]);
    v[0] = 999;
    BSP_DShot_Write(v);
    CHECK(g_dbg_dshot_fault && g_dbg_dshot_last[0] == 0);
    /* Simulate a reset, then fail the fifth stream during refresh. */
    g_dbg_dshot_fault = 0;
    v[0] = 150;
    BSP_DShot_Write(v);
    CHECK(g_dbg_dshot_last[0] != 0);
    htim1.Instance->DIER = htim3.Instance->DIER = 0;
    fail_start = starts + 5;
    unsigned sent = g_dbg_dshot_send_count;
    BSP_DShot_Refresh();
    CHECK(aborts == 4 && g_dbg_dshot_fault && g_dbg_dshot_send_count==sent);
    CHECK(!htim1.Instance->DIER && !htim3.Instance->DIER);
    BSP_DShot_Refresh();
    for (int i=0;i<8;i++) {
        CHECK(!g_dbg_dshot_last[i]);
        for (int k=0;k<18;k++) CHECK(BSP_DShot_DmaBuf[i][k]==(k<16 ? 30 : 0));
    }
}
static void test_pid(void)
{
    PID_Info_TypeDef pid = {0};
    float param[] = {1,0,100,0.5f,0.1f,100,200};
    PID_Init(&pid, PID_POSITION, param);
    CHECK(PID_Calculate(&pid, 1, 0) == 1);
    CHECK(PID_Calculate(&pid, 0, 0) == 0);
    pid.PID_Calc_Clear(&pid);
    CHECK(PID_Calculate(&pid, -1, 0) == -1);
}
static void test_gate(void)
{
    MoveGate_t gate = {0};
    RovControl_t ctrl = {.Mode=RovStart, .Source=3};
    RovHealth_t h = {0};
    uint32_t t = 10000;
    h.control = h.command = h.imu = t;
    CHECK(Move_CheckSafety(&gate,&ctrl,&h,t,ImuInit,false) & Move_Block_NotArmed);
    CHECK(Move_CheckSafety(&gate,&ctrl,&h,t,ImuInit,true) & Move_Block_Neutral);
    ctrl.Neutral = 1;
    h.command = ++t;
    Move_CheckSafety(&gate,&ctrl,&h,t,ImuInit,true);
    ctrl.Neutral = 0;
    h.command = ++t;
    CHECK(!Move_CheckSafety(&gate,&ctrl,&h,t,ImuInit,true));
    h.imu = t + 55;
    CHECK(Move_CheckSafety(&gate,&ctrl,&h,t+55,ImuInit,true) & Move_Block_Stale);
    t += 60;
    h.control = h.command = t;
    CHECK(Move_CheckSafety(&gate,&ctrl,&h,t,ImuInit,true) & Move_Block_Neutral);
    ctrl.Neutral = 1;
    h.command = ++t;
    Move_CheckSafety(&gate,&ctrl,&h,t,ImuInit,true);
    ctrl.Neutral = 0;
    ctrl.Mode |= DeepinControl;
    CHECK(Move_CheckSafety(&gate,&ctrl,&h,t,ImuInit,true) & Move_Block_DepthInvalid);
    ctrl.Source = 2;
    CHECK(Move_CheckSafety(&gate,&ctrl,&h,t,ImuInit|PressureInit,true) & Move_Block_Neutral);
}
/* Deterministic 5 ms steps across tick rollover, with repeated link dropouts. */
static void test_long_run(void)
{
    MoveGate_t gate = {0};
    RovControl_t ctrl = {.Source=Control_Src_Host};
    RovHealth_t h = {0};
    unsigned released = 0;
    for (unsigned i=0; i<360000; i++) {
        uint32_t t = UINT32_MAX - 40000U + i * 5U;
        unsigned phase = i % 1000U;
        h.imu = h.control = t;
        if (phase < 800) h.command = t;
        ctrl.Neutral = phase == 10;
        ctrl.Mode = ctrl.Neutral ? 0 : RovStart;
        unsigned block = Move_CheckSafety(&gate,&ctrl,&h,t,ImuInit,i>=800);
        if (!block) released++;
        if ((block == 0) != (i>=1000 && phase>10 && phase<899)) {
            CHECK(0);
            break;
        }
    }
    CHECK(released == 359U * 888U);
}
static void finish_ano(uint8_t *p, int n)
{
    uint8_t a = 0, b = 0;
    for (int i=0; i<n-2; i++) { a += p[i]; b += a; }
    p[n-2] = a;
    p[n-1] = b;
    CHECK(AnoRx_Hook(p,n) == n);
}

static void test_arbitration(void)
{
    uint8_t cmd[11] = {0xaa,0xaf,1,0xe0,3,0,0x10,0,1};
    uint8_t axes[36] = {0xaa,0xaf,1,0x40,28,0,123};
    now = 100;
    finish_ano(cmd,11);
    CHECK(!s_have_axes && !s_pending.lock);
    finish_ano(axes,36);
    CHECK(s_have_axes && !s_pending.lock && s_pending.CH1 == 123);
    finish_ano(cmd,11);
    CHECK(s_pending.lock && s_pending.CH1 == 123);
    now += SOURCE_STALE_MS;
    finish_ano(cmd,11);
    CHECK(!s_pending.lock && !s_pending.CH1 && !s_have_axes);

    uint32_t tick = now - 5000U;
    App_WaitNext(&tick,2);
    CHECK(now == 601 && tick == now);
    now = tick = UINT32_MAX;
    App_WaitNext(&tick,2);
    CHECK(now == 1 && tick == now);

    RovControl_t ctrl = {0};
    MiniPC_Ctrl_t hc = {.linked=1, .forward=1000};
    Control_FromHost(&hc,&ctrl);
    CHECK(!ctrl.SpeedY && !(ctrl.Mode & RovStart));
    hc.motion_valid = hc.depth_hold = 1;
    hc.vertical = -1000;
    ctrl.PositionZ = 2.0f;
    Control_FromHost(&hc,&ctrl);
    CHECK(ctrl.SpeedY == 1000 && ctrl.Mode & RovStart);
    CHECK(ctrl.PositionZ > 2.0f && ctrl.PositionZ <= 2.0101f);
    CHECK(Control_StepDepth(0, -1000) == 0.0f);
    CHECK(Control_StepDepth(8, 1000) == 8.0f);
    hc.neutral = 1;
    Control_FromHost(&hc,&ctrl);
    /* 定深开启时四轴回中仍是保持帧，不能撤掉解锁。 */
    CHECK(!ctrl.SpeedY && (ctrl.Mode & RovStart) && (ctrl.Mode & DeepinControl));
    hc.depth_hold = 0;
    Control_FromHost(&hc,&ctrl);
    CHECK(!ctrl.SpeedY && !(ctrl.Mode & RovStart));
}

#include "motion.inc"

int main(void)
{
    test_host(); test_remote(); test_motion(); test_output(); test_pid(); test_gate(); test_long_run(); test_arbitration();
    return failures != 0;
}
