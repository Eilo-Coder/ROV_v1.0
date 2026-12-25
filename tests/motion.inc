/* Exercise the actual 5 ms loop with controlled queue snapshots and no hardware. */
osMessageQueueId_t ImuMessageQueueHandle, RovStatusQueueHandle;
static RovControl_t command;
static PressureMsg_t pressure;
static ImuMsg_t pose;
static jmp_buf finished;
static uint32_t step;
static float battery;
static int frozen_command, empty_command;
static SbusMsg_t radio;
static AnoRemoteMsg_t remote;
static void check_command(const RovControl_t *ctrl);
uint16_t App_RovGetStatus(void) {return ImuInit | PressureInit;}
float BSP_ADC_GetBatteryVoltage(void) {return battery;}

int xQueuePeek(void *q,void *v,int timeout)
{
    (void)timeout;
    if (q == &radio) *(SbusMsg_t *)v = radio;
    else if (q == &remote) *(AnoRemoteMsg_t *)v = remote;
    else if (q == &command) {
        if (empty_command) return 0;
        if (!frozen_command) {
            g_rov_health.control = g_rov_health.command = g_rov_health.imu = now;
            if (now % 20 == 0) g_rov_health.pressure = now;
        }
        *(RovControl_t *)v = command;
    } else if (q == &pressure) *(PressureMsg_t *)v = pressure;
    else if (q == &pose) *(ImuMsg_t *)v = pose;
    return 1;
}

static void next_frame(void);
int xQueueOverwrite(void *q,const void *v)
{
    if (q == &command) check_command(v);
    if (q == &step && now >= DSHOT_ARM_TIME_MS) next_frame();
    return 1;
}

static void next_frame(void)
{
    switch (step++) {
    case 0:
        CHECK(g_dbg_move_block == Move_Block_NotStarted);
        command.Neutral = 0;
        command.Mode = RovStart | DeepinControl;
        command.PositionZ = 2;
        g_dbg_capture_axis = 2;
        break;
    case 1:
        CHECK(!g_dbg_move_block && g_dbg_move_axis[2] > 0);
        break;
    case 200:
        CHECK(g_dbg_capture_axis == 0 && g_dbg_capture_count == 128);
        CHECK(g_dbg_capture_samples[127].target == 2 && g_dbg_capture_samples[127].axis == 800);
        CHECK(g_dbg_capture_samples[127].prop[1] == 320);
        CHECK(g_dbg_capture_samples[127].tick - g_dbg_capture_samples[0].tick == 635);
        CHECK(g_dbg_move_prop[1] > 0 && g_dbg_move_prop[4] < 0);
        CHECK(g_dbg_move_prop[6] < 0 && g_dbg_move_prop[7] > 0);
        CHECK(g_dbg_dshot_last[1] > 48 && g_dbg_dshot_last[4] > 1048);
        command.PositionZ = 2.1f;
        break;
    case 201:
        CHECK(Move_Pid_Depth.Target == 2.0f); /* same pressure sample */
        break;
    case 204:
        CHECK(Move_Pid_Depth.Target == 2.1f && Move_Pid_Depth.Dout == 0);
        command.Mode = RovStart | PitchRollControl;
        pose.roll = 2.0f / 57.29577951f;
        break;
    case 220:
        CHECK(g_dbg_move_axis[4] > 70);
        CHECK(Move_Pid_Roll.Integral < -20);
        command.Mode |= YawControl;
        pose.yaw = 179.0f / 57.29577951f;
        command.AngleYaw = -179.0f;
        break;
    case 221:
        CHECK(Move_Pid_Roll.Integral < -20);
        CHECK(Move_Pid_Yaw.Err[0] > 1.99f && Move_Pid_Yaw.Err[0] < 2.01f);
        pose.yaw = -179.0f / 57.29577951f;
        break;
    case 222:
        CHECK(fabsf(Move_Pid_Yaw.Dout) < 1000);
        command.Mode = RovStart;
        command.SpeedX = command.SpeedY = command.SpeedYaw = 999;
        break;
    case 300:
        CHECK(abs(g_dbg_move_prop[5]) <= 600 && abs(g_dbg_move_prop[5]) >= 599);
        CHECK(abs(3*g_dbg_move_prop[0] - g_dbg_move_prop[5]) <= 2);
        CHECK(Move_Pid_Roll.Integral == 0);
        command.SpeedX = command.SpeedYaw = 0;
        command.SpeedY = 200;
        battery = 18.01f;
        break;
    case 301:
        CHECK(fabsf(g_dbg_move_axis[1]-200.0f) < 5);
        /* The steady mixed command was +600 on #5. One filtered tick toward +240. */
        CHECK(g_dbg_move_prop[5] >= 526 && g_dbg_move_prop[5] <= 530);
        command.Mode = RovStart | DeepinControl;
        pressure.connect_sta = 0;
        break;
    case 302:
        CHECK(g_dbg_move_block & Move_Block_DepthInvalid);
        for (int i=0;i<8;++i) CHECK(!g_dbg_dshot_last[i]);
        pressure.connect_sta = 1;
        break;
    case 303:
        CHECK(g_dbg_move_block & Move_Block_Neutral);
        command = (RovControl_t){.Source=Control_Src_Host,.Neutral=1};
        break;
    case 304:
        CHECK(g_dbg_move_block == Move_Block_NotStarted);
        command.Neutral = 0;
        command.Mode = RovStart | PitchRollControl;
        pressure.depth = 0;
        break;
    case 360:
        CHECK(g_dbg_move_prop[1] == 0 && Move_Pid_Roll.Integral == 0);
        pressure.connect_sta = 0;
        break;
    case 361:
        CHECK(g_dbg_move_prop[1] == 0 && g_dbg_move_axis[4] == 0);
        pressure.connect_sta = 1;
        pressure.depth = 1.5f;
        command.Mode = RovStart | DeepinControl | FuzzyDepth;
        command.PositionZ = 1.0f;
        break;
    case 362:
        g_dbg_capture_axis = 2;
        CHECK(!g_dbg_move_block && g_dbg_move_axis[2] < 0);
        CHECK(fabsf(Move_FuzzyDepth.Param.Dt - 0.02f)<0.0001f);
        break;
    case 370:
        CHECK(g_dbg_capture_samples[0].target == 1.0f && g_dbg_capture_samples[0].output < 0);
        CHECK(g_dbg_move_prop[1] < 0 && g_dbg_move_prop[4] > 0);
        command.Mode = RovStart | DeepinControl;
        command.PositionZ = 2.0f;
        break;
    case 371:
        CHECK(Move_Pid_Depth.HasHistory && Move_Pid_Depth.Dout == 0);
        CHECK(Move_FuzzyDepth.FirstCall);
        command.Source = Control_Src_Sbus;
        break;
    case 372:
        CHECK(g_dbg_move_block & Move_Block_Neutral);
        CHECK(!Move_Pid_Depth.HasHistory);
        for (int i=0;i<8;++i) CHECK(!g_dbg_dshot_last[i]);
        longjmp(finished,1);
    }
}

/* Full C1 frames -> actual ControlTask -> arbitration, tracking and reacquisition. */
static void send_c1(uint8_t flags, uint8_t down, uint8_t forward)
{
    uint8_t frame[17] = {0x7f,0xf7,1,0xc1,11,forward,0,0,0,0,0,0,down,flags};
    frame[16] = (uint8_t)(flags + down + forward);
    push(frame,17);
    CHECK(MiniPC_Data_Check());
}

static void check_command(const RovControl_t *ctrl)
{
    switch (step++) {
    case 0:
        CHECK(ctrl->Neutral && !ctrl->Mode && ctrl->Source == Control_Src_Host);
        send_c1(1,255,0); /* 1000 filtered to 500 on first frame */
        break;
    case 1:
        CHECK(ctrl->PositionZ == 1.5f && ctrl->SpeedZ == 0);
        CHECK(!!(ctrl->Mode & FuzzyDepth) == USE_FUZZY_DEPTH);
        break;
    case 2:
        CHECK(fabsf(ctrl->PositionZ - 1.505f) < 0.00001f);
        send_c1(3,0,255);
        break;
    case 3:
        CHECK(fabsf(ctrl->PositionZ - 1.505f) < 0.00001f);
        CHECK(ctrl->AngleYaw == 30 && (ctrl->Mode & 15) == 15);
        Attitude_Info.yaw_deg = 43;
        pressure.depth = 2.0f;
        break;
    case 4:
        CHECK(ctrl->AngleYaw == 30 && ctrl->PositionZ < 1.51f);
        radio = (SbusMsg_t){.Connect=1,.CH1=1024,.CH2=1024,.CH3=1024,.CH4=1024,.CH5=0,.CH7=1800};
        g_rov_health.sbus = now;
        break;
    case 5:
        CHECK(ctrl->Source == Control_Src_Sbus && ctrl->Neutral);
        radio.CH5 = 1800;
        radio.CH3 = 1500;
        break;
    case 6:
        CHECK(ctrl->PositionZ == 2.0f && ctrl->AngleYaw == 43);
        Attitude_Info.yaw_deg = 48;
        break;
    case 7:
        CHECK(ctrl->PositionZ > 2.0f && ctrl->AngleYaw == 43);
        radio.Connect = 0;
        remote = (AnoRemoteMsg_t){.Connect=1,.lock=0};
        g_rov_health.ano = now;
        break;
    case 8:
        CHECK(ctrl->Source == Control_Src_Ano && !ctrl->Mode);
        remote.Connect = 0;
        pressure.depth = 2.5f;
        break;
    case 9:
        CHECK(ctrl->Source == Control_Src_Host && ctrl->PositionZ == 2.5f && ctrl->AngleYaw == 48);
        pressure.connect_sta = 0;
        break;
    case 10: {
        /* Feedback returns between ControlTask and MoveTask. No dive to a fake target. */
        CHECK((ctrl->Mode & DeepinControl) && !(ctrl->Mode & RovStart));
        MoveGate_t gate = {.last_command=now,.source=ctrl->Source,.neutral_seen=true};
        RovHealth_t health = {.imu=now,.pressure=now,.control=now,.command=now};
        CHECK(Move_CheckSafety(&gate,ctrl,&health,now,ImuInit|PressureInit,true) & Move_Block_DepthInvalid);
        CHECK(!gate.neutral_seen);
        pressure.connect_sta = 1;
        pressure.depth = 2.7f;
        g_rov_health.pressure = now;
        break;
    }
    case 11:
        CHECK((ctrl->Mode & RovStart) && ctrl->PositionZ == 2.7f);
        g_rov_health.pressure = now - PRESSURE_STALE_MS;
        break;
    case 12:
        CHECK(!(ctrl->Mode & RovStart));
        pressure.depth = DEPTH_MAX_TARGET + 0.001f;
        g_rov_health.pressure = now;
        break;
    case 13:
        CHECK(!(ctrl->Mode & RovStart));
        pressure.depth = 0.3f;
        break;
    case 14:
        CHECK((ctrl->Mode & RovStart) && ctrl->PositionZ == 0.3f);
        longjmp(finished,1);
    }
}

/* Replays must never advance the LPF, depend on counters, or carry a stale command. */
static void test_refresh(void)
{
    const RovControl_t active = {.Mode=RovStart, .Source=Control_Src_Host};
    uint32_t saved = g_dbg_dshot_send_count;
    frozen_command = 1;
    PressureMsg_t saved_depth=pressure;
    for (int scenario=0; scenario<15; ++scenario) {
        uint32_t tick = now = UINT32_MAX-2U;
        command = active;
        MoveGate_t gate = {.last_command=now, .source=active.Source, .neutral_seen=true};
        g_rov_health.imu = g_rov_health.control = g_rov_health.command = now;
        BSP_DShot_StopAll();
        int16_t req[8]={100,0,0,0,0,0,0,0};
        BSP_DShot_Write(req);
        CHECK(req[0]==-20);
        empty_command = scenario==4;
        if (scenario==1) {command.Neutral=1; command.Mode=0;}
        if (scenario==2) command.Source=Control_Src_Ano;
        if (scenario==3) g_rov_health.imu -= IMU_STALE_MS-1;
        if (scenario==5) g_rov_health.command -= SOURCE_STALE_MS-1;
        if (scenario==6) now += 50U; /* no catch-up burst */
        if (scenario==7) g_rov_health.control -= CONTROL_STALE_MS-1;
        if (scenario==8) g_dbg_dshot_send_count=UINT32_MAX-7U;
        if (scenario==9) {
            command.Mode |= DeepinControl;
            g_rov_health.pressure = now - (PRESSURE_STALE_MS-1);
        }
        if (scenario>=10) {
            command.Mode |= DeepinControl;
            g_rov_health.pressure = now;
            pressure=(PressureMsg_t){.depth=1.5f,.connect_sta=1};
            if (scenario==10) pressure.depth=DEPTH_MAX_TARGET+0.001f;
            if (scenario==11) pressure.depth=DEPTH_MIN_FEEDBACK_M-0.001f;
            if (scenario==12) pressure.depth=NAN;
            if (scenario==13) pressure.connect_sta=0;
        }
        uint32_t before=g_dbg_dshot_send_count;
        Move_WaitRefresh(&tick,scenario>=9 ? &command : &active,&gate,0);
        if (scenario==6) {
            CHECK(g_dbg_dshot_send_count == before && tick==now);
            continue;
        }
        CHECK(g_dbg_dshot_send_count-before==32U && now==2U);
        if (scenario==0 || scenario==8 || scenario==14) {
            CHECK(g_dbg_dshot_last[0]==1068 && BSP_DShot_LpfPrev[0]==-20);
        } else {
            for (int i=0;i<8;i++) CHECK(!g_dbg_dshot_last[i] && !BSP_DShot_LpfPrev[i]);
            if (scenario!=1) CHECK(!gate.neutral_seen);
        }
    }
    pressure=saved_depth;
    frozen_command = empty_command = 0;
    printf("DShot: 1 ms refresh, 5 ms control, 15 timing and safety cases\n");
    g_dbg_dshot_send_count = saved;
    now = 0;
    BSP_DShot_StopAll();
}

static void test_motion(void)
{
    RovControl_t c = {0};
    MiniPC_Ctrl_t h = {.motion_valid=1,.vertical=800};
    Control_FromHost(&h,&c);
    CHECK(c.SpeedZ == -800);
    CHECK(fabsf(Control_LimitDepthLead(1.2f,1.6f,1.0f)-1.30f)<1e-6f);
    CHECK(fabsf(Control_LimitDepthLead(0.8f,0.4f,1.0f)-0.70f)<1e-6f);
    CHECK(Control_LimitDepthLead(1.5f,1.5f,0.5f)==1.5f);
    CHECK(Control_LimitDepthLead(1.5f,1.6f,0.5f)==1.5f);
    CHECK(Control_LimitDepthLead(1.5f,1.4f,0.5f)==1.4f);
    CHECK(fabsf(Control_StepDepth(1.0f,250)-1.0025f)<1e-6f);
    h.vertical = -800;
    Control_FromHost(&h,&c);
    CHECK(c.SpeedZ == 800);
    h.depth_hold = 1;
    Control_FromHost(&h,&c);
    CHECK(c.Mode == (RovStart | DeepinControl));
    h = (MiniPC_Ctrl_t){.motion_valid=1,.stabilize=1};
    Control_FromHost(&h,&c);
    CHECK(c.Mode & PitchRollControl);
    h = (MiniPC_Ctrl_t){.motion_valid=1,.forward=500};
    c = (RovControl_t){0};
    Attitude_Info.yaw_deg = 30;
    Control_FromHost(&h,&c);
    Attitude_Info.yaw_deg = 35;
    Control_FromHost(&h,&c);
    CHECK((c.Mode & YawControl) && c.AngleYaw == 30);
    h.yawrate = 1000;
    Control_FromHost(&h,&c);
    /* 平移中打偏航杆：目标跟随当前航向，手动转速直接透传，松杆保持新航向。 */
    CHECK(c.AngleYaw == 35 && c.SpeedYaw == -1000 && (c.Mode & YawControl));
    c.AngleYaw = -179.9f;
    Attitude_Info.yaw_deg = -179.9f;
    Control_FromHost(&h,&c);
    CHECK(fabsf(c.AngleYaw + 179.9f) < 0.001f);
    for (int i=0;i<2000;i++) Control_FromHost(&h,&c);
    CHECK(fabsf(Control_WrapYaw(c.AngleYaw-Attitude_Info.yaw_deg)) < 0.001f);
    float remembered = c.AngleYaw;
    h.yawrate = 0;
    Attitude_Info.yaw_deg = 10;
    Control_FromHost(&h,&c);
    CHECK(c.AngleYaw == remembered);
    h.yawrate = 1000;
    h.forward = 0;
    Control_FromHost(&h,&c);
    CHECK(c.SpeedYaw == -1000 && !(c.Mode & YawControl));
    AnoRemoteMsg_t ano = {.CH3=500,.lock=1};
    Control_FromAno(&ano,&c);
    CHECK(c.SpeedZ == -500);

    LowPassFilter1p_Info_TypeDef filter = {.Initialized=true};
    LowPassFilter1p_Init(&filter,0.5f);
    CHECK(LowPassFilter1p_Update(&filter,10) == 10);

    PID_Info_TypeDef controller = {0};
    float params[] = {10,1,10,0,0,5000,100};
    PID_Init(&controller,PID_POSITION,params);
    for(int i=0;i<40;i++) PID_Calculate(&controller,20,0);
    CHECK(controller.Integral == 0);
    CHECK(PID_Calculate(&controller,0,0) == 0);
    CHECK(PID_Calculate(&controller,NAN,0) == 0 && !controller.HasHistory);

    float sample_params[] = {1,1,100,0,0,1000,500};
    PID_Init(&controller,PID_POSITION,sample_params);
    PID_CalculateSample(&controller,2,1,4,false);
    PID_CalculateSample(&controller,2,1.25f,4,false);
    CHECK(controller.Dout == -6.25f && controller.Integral == 7);
    PID_CalculateSample(&controller,3,1.25f,4,false);
    CHECK(controller.Dout == 0);
    controller.PID_Calc_Clear(&controller);
    PID_CalculateSample(&controller,179.9f,179.9f,1,true);
    PID_CalculateSample(&controller,179.9f,-179.9f,1,true);
    CHECK(fabsf(controller.Dout + 20) < 0.01f);
    static DMA_HandleTypeDef dma[8];
    for (int i=0;i<8;i++) {
        TIM_HandleTypeDef *t = i<4 ? &htim1 : &htim3;
        t->hdma[i%4] = &dma[i];
        dma[i].State = HAL_DMA_STATE_READY;
    }
    RovControlQueueHandle=&command;
    PressureMessageQueueHandle=&pressure;
    ImuMessageQueueHandle=&pose;
    RovStatusQueueHandle=&step;
    pressure = (PressureMsg_t){.depth=1.5f,.connect_sta=1};
    command = (RovControl_t){.Source=Control_Src_Host,.Neutral=1};
    now = step = 0;
    battery = 0;
    if (!setjmp(finished)) MoveTaskFunction(NULL);
    CHECK(step == 373);
    /* 1 ms refresh from first zero frame, 5 ms PID cadence retained. */
    CHECK(now == 4000U + 372U * 5U);
    CHECK(g_dbg_dshot_send_count == (now + 1U) * 8U);
    PressureMsg_t saved_pressure=pressure;
    /* Exercise the actual pressure -> HostTask -> D1 path at water surface + 10 cm. */
    frozen_command=1;
    pressure = (PressureMsg_t){.connect_sta=1,.depth=0.100f,.temp=1630};
    g_rov_health.pressure=now;
    Host_SendAck();
    CHECK(g_dbg_depth_valid && tx_len==42 && transmitted[5]==10 && transmitted[39]==16);
    now+=100;
    Host_SendAck();
    CHECK(!g_dbg_depth_valid && !transmitted[5] && !transmitted[39]);
    pressure.connect_sta=0;
    now+=50;
    g_rov_health.pressure=now;
    Host_SendAck();
    CHECK(!g_dbg_depth_valid && !transmitted[5] && !transmitted[39]);
    frozen_command=0;
    pressure=saved_pressure;
    test_refresh();
    /* Ten centimetres of stationary error in either direction, no voltage correction. */
    for (int sign=-1; sign<=1; sign+=2) {
        RovControl_t hold = {.Mode=RovStart|DeepinControl,.Source=Control_Src_Host,
                             .PositionZ=1.0f+sign*0.10f};
        Move_ClearPid();
        BSP_DShot_StopAll();
        int16_t applied[8];
        for (int j=0; j<100; j++) {
            float a[6]={0,0,Move_Depth(&hold,1.0f,1000+(j/4)*20)};
            Move_Output(&hold,a,applied);
        }
        CHECK(applied[1]==sign*102 && applied[4]==-sign*102);
        CHECK(applied[6]==-sign*102 && applied[7]==sign*102);
        CHECK(!applied[0] && !applied[2] && !applied[3] && !applied[5]);
        CHECK(Move_Pid_Depth.Dout==0);
        hold.PositionZ=1;
        CHECK(fabsf(Move_Depth(&hold,1,1500))<1e-5f);
    }
    Move_ClearPid();
    BSP_DShot_StopAll();
    /* Captured GST C1: both speed sliders at 50%, full stick sends 25. */
    uint8_t gst[17] = {0x7f,0xf7,1,0xc1,11,25,0,0,0,0,0,0,0,0,28,0,0x78};
    MiniPC_UART_Init();
    for (int i=0; i<32; ++i) {
        now += 31;
        push(gst,17);
        CHECK(MiniPC_Data_Check());
    }
    CHECK(MiniPC_GetCtrl()->forward == 250);
    RovControl_t host = {.Source=Control_Src_Host};
    Control_FromHost(MiniPC_GetCtrl(), &host);
    CHECK(host.SpeedY == 250 && host.Mode == (RovStart|YawControl));
    int16_t prop[8];
    float axes[6] = {0,host.SpeedY};
    for (int i=0; i<80; ++i) Move_Output(&host,axes,prop);
    CHECK(prop[0] == 300 && prop[2] == 300 && prop[3] == 300 && prop[5] == 300);
    CHECK(g_dbg_dshot_last[0] == 348 && !g_dbg_dshot_last[1]);
    printf("C1 25 -> Y %d -> prop %d -> DShot %u\n",host.SpeedY,prop[0],g_dbg_dshot_last[0]);
    /* Full lift, then combine manual translation with depth & heading corrections. */
    float lift[6] = {0,0,-250};
    host.Mode = RovStart;
    for (int i=0; i<80; ++i) Move_Output(&host,lift,prop);
    const int16_t expected_lift[8] = {0,-300,0,0,300,0,300,-300};
    CHECK(!memcmp(prop,expected_lift,sizeof(prop)));
    CHECK(g_dbg_dshot_last[1]==1348 && g_dbg_dshot_last[7]==1348);
    CHECK(g_dbg_dshot_last[4]==348 && g_dbg_dshot_last[6]==348);
    float mix[6] = {0,200,100,0,0,100};
    host.Mode = RovStart | DeepinControl | YawControl;
    for (int i=0; i<80; ++i) Move_Output(&host,mix,prop);
    CHECK(prop[0]==200 && prop[3]==280 && prop[1]==40 && prop[4]==-40);
    for (int src=Control_Src_Sbus; src<=Control_Src_Ano; ++src) {
        RovControl_t rc = {.Source=src,.Mode=RovStart};
        for (int i=0; i<80; ++i) Move_Output(&rc,mix,prop);
        CHECK(prop[0]==40 && prop[3]==120 && prop[1]==40 && prop[4]==-40);
    }
    host.Mode = RovStart;
    float zero[6] = {0};
    Move_Output(&host,zero,prop);
    for (int i=0;i<8;++i) CHECK(!prop[i] && !g_dbg_dshot_last[i]);
    send_c1(0,0,0);
    CHECK(MiniPC_GetCtrl()->neutral && !MiniPC_GetCtrl()->forward);
    for (int i=0; i<40; ++i) send_c1(0,0,255);
    CHECK(MiniPC_GetCtrl()->forward == 1000);
    BSP_DShot_StopAll();
    /* All 3^6 combinations at both limits and zero. */
    for (unsigned i=0; i<729; ++i) {
        unsigned combination = i;
        float axis[6];
        for (unsigned j=0; j<6; ++j) {
            axis[j] = ((int)(combination%3)-1)*999.0f;
            combination /= 3;
        }
        int16_t applied[8];
        Move_Output(&host,axis,applied);
        for(unsigned j=0; j<8; ++j) CHECK(abs(applied[j]) <= THRUSTER_OUTPUT_LIMIT);
    }
    BSP_DShot_StopAll();
    float small[8] = {0.6f,-0.6f,0.4f,-0.4f,0,0,0,0};
    int16_t values[8];
    for (unsigned i=0; i<50; ++i) BSP_DShot_WriteFloat(small, values);
    CHECK(values[0] == -1 && values[1] == 1 && !values[2] && !values[3]);
    BSP_DShot_StopAll();
    CHECK(!g_dbg_dshot_last[0] && !g_dbg_dshot_last[1]);
    Attitude_Info.yaw_deg = 30;
    SbusMessageQueueHandle = &radio;
    AnoRemoteRxQueueHandle = &remote;
    step=0;
    MiniPC_UART_Init();
    send_c1(0,0,0);
    g_rov_health.pressure=now;
    if (!setjmp(finished)) ControlTask_Function(NULL);
    CHECK(step == 15);
    printf("Motion replay: 373 output frames after warm-up, 15 source transitions/commands, fuzzy=%d\n",USE_FUZZY_DEPTH);
}
