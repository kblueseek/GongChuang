/**
 * @attention  
 * @brief       
 * @details     
 */

#include "header.h"

/* 200 Hz。CAN1 当前 1 Mbps：每拍 4 轮 0xAA 广播（6 包）+ 云台两轴 ZDT 单机帧
   + 达妙 MIT 帧，共约 9 帧、最坏约 1.1~1.3 ms；加上 6 路 ZDT 100Hz 回传和达妙
   200Hz 回传，总线目标负载约四成，仍留有余量（实车以错误计数/示波器为准）。*/
#define CHASSIS_TASK_UPDATE_TICK 5
#define WHEEL_M_PER_COUNT  ((2.0f * PI * WHEEL_RADIUS_M) / 65536.0f)
#define CHASSIS_HEADING_ENABLE        1       /* 1=启用航向修正 0=退回手动自旋指令 */
#define CHASSIS_HEADING_YAW_DIR       (1.0f)
#define CHASSIS_RETURN_ARRIVED_M      0.02f   /* m，距零点小于此值判回零到位并停车 */

static ZdtMulti_t s_MultiCtx;
Chassis_t Chassis;

/* 已装进 PID 的调参版本号。PiTune.Version 变了才重装增益。 */
static uint32_t s_TuneVersion = 0;

/* 参数回显节奏：0=空闲，1..22=下一拍要回显的参数。
   调参帧在串口中断里解析，只把 Version+1；回显放到这里逐拍发一条，
   既避开了中断里阻塞发送，也不会在 5ms 控制周期里连发 22 帧把底盘卡住。*/
static uint8_t s_TuneEchoStep = 0;

/* 已装进底盘 PID 的增益。Version 只要变（哪怕是调云台 PID）都会进来，
   所以底盘这里再比一次具体数值，避免白清积分。 */
static float s_LastPosKp = -1.0f, s_LastPosKi = -1.0f, s_LastPosKd = -1.0f;
static float s_LastHeadKp = -1.0f, s_LastHeadKi = -1.0f, s_LastHeadKd = -1.0f;

/* 把上位机下发的增益装进两个环。只在参数真的变化时调用（PID_SetGains 会清积分）。 */
static void Chassis_ApplyTune(void)
{
    if (PiTune.Version == s_TuneVersion)
        return;
    s_TuneVersion = PiTune.Version;

    if (PiTune.PosKp != s_LastPosKp || PiTune.PosKi != s_LastPosKi ||
        PiTune.PosKd != s_LastPosKd) {
        s_LastPosKp = PiTune.PosKp;
        s_LastPosKi = PiTune.PosKi;
        s_LastPosKd = PiTune.PosKd;
        PID_SetGains(&Chassis.PosPidX, PiTune.PosKp, PiTune.PosKi, PiTune.PosKd);
        PID_SetGains(&Chassis.PosPidY, PiTune.PosKp, PiTune.PosKi, PiTune.PosKd);
    }

    if (PiTune.HeadingKp != s_LastHeadKp || PiTune.HeadingKi != s_LastHeadKi ||
        PiTune.HeadingKd != s_LastHeadKd) {
        s_LastHeadKp = PiTune.HeadingKp;
        s_LastHeadKi = PiTune.HeadingKi;
        s_LastHeadKd = PiTune.HeadingKd;
        PID_SetGains(&Chassis.HeadingPid,
                     PiTune.HeadingKp, PiTune.HeadingKi, PiTune.HeadingKd);
    }

    if (s_TuneEchoStep == 0)
        s_TuneEchoStep = 1;             /* 开始把当前整套参数回报给上位机 */
}

/* 每拍最多回显一条参数，22 拍（110ms）走完一轮。连续拖动滑杆时循环滚动，
   上位机最终能看到全部最新值。 */
static void Chassis_TuneEchoTick(void)
{
    uint8_t id;
    float v;

    if (s_TuneEchoStep == 0)
        return;

    id = (uint8_t)(PI_TUNE_MAX_VX + (s_TuneEchoStep - 1));   /* id 连续 0x01..0x16 */
    switch (id) {
    case PI_TUNE_MAX_VX:    v = PiTune.MaxSpeedX;    break;
    case PI_TUNE_MAX_VY:    v = PiTune.MaxSpeedY;    break;
    case PI_TUNE_MAX_WZ:    v = PiTune.MaxSpeedW;    break;
    case PI_TUNE_MAX_RPM:   v = PiTune.MaxWheelRpm;  break;
    case PI_TUNE_POS_KP:    v = PiTune.PosKp;        break;
    case PI_TUNE_POS_KI:    v = PiTune.PosKi;        break;
    case PI_TUNE_POS_KD:    v = PiTune.PosKd;        break;
    case PI_TUNE_HEAD_KP:   v = PiTune.HeadingKp;    break;
    case PI_TUNE_HEAD_KI:   v = PiTune.HeadingKi;    break;
    case PI_TUNE_HEAD_KD:   v = PiTune.HeadingKd;    break;
    case PI_TUNE_GIMBAL_KP: v = PiTune.GimbalKp;     break;
    case PI_TUNE_GIMBAL_KI: v = PiTune.GimbalKi;     break;
    case PI_TUNE_GIMBAL_KD: v = PiTune.GimbalKd;     break;
    case PI_TUNE_GIMBAL_LIFT_KP: v = PiTune.GimbalLiftKp; break;
    case PI_TUNE_GIMBAL_LIFT_KI: v = PiTune.GimbalLiftKi; break;
    case PI_TUNE_GIMBAL_LIFT_KD: v = PiTune.GimbalLiftKd; break;
    case PI_TUNE_GIMBAL_EXT_KP:  v = PiTune.GimbalExtKp;  break;
    case PI_TUNE_GIMBAL_EXT_KI:  v = PiTune.GimbalExtKi;  break;
    case PI_TUNE_GIMBAL_EXT_KD:  v = PiTune.GimbalExtKd;  break;
    case PI_TUNE_GIMBAL_YAW_SPEED:  v = PiTune.GimbalYawSpeed;  break;
    case PI_TUNE_GIMBAL_LIFT_SPEED: v = PiTune.GimbalLiftSpeed; break;
    case PI_TUNE_GIMBAL_EXT_SPEED:  v = PiTune.GimbalExtSpeed;  break;
    default:
        s_TuneEchoStep = 0;
        return;
    }

    PiComm_SendTune(id, v);
    s_TuneEchoStep = (s_TuneEchoStep >= 22) ? 0 : (uint8_t)(s_TuneEchoStep + 1);
}

/* 限幅工具：上限**只取上位机值**（PiTune），固件里已经没有对应的速度宏了。
   PiComm_TuneReset() 里的数字只是树莓派连上前的初值；运行时到这里就只剩这一个限幅。
   0（或负值/NaN）= 该方向锁 0，这是上位机的明确选择。 */
static float Chassis_Limit(float value, float limit)
{
    if (!(limit > 0.0f))
        limit = 0.0f;
    return ConstrainF(value, limit, -limit);
}

/* 位置环二维速度等比例限幅：X/Y 任一方向超限时按比例缩小整个向量，
   保持斜向运动方向不变，不再分别截断把轨迹拧弯。
   某轴限幅 <=0 时仍按原语义锁死该轴，不影响另一轴。 */
static void Chassis_LimitVectorXY(float* vx, float* vy)
{
    float scale = 1.0f;

    if (!(PiTune.MaxSpeedX > 0.0f)) {
        *vx = 0.0f;
    } else {
        float ax = fabsf(*vx);
        if (ax > PiTune.MaxSpeedX)
            scale = PiTune.MaxSpeedX / ax;
    }

    if (!(PiTune.MaxSpeedY > 0.0f)) {
        *vy = 0.0f;
    } else {
        float ay = fabsf(*vy);
        if (ay > PiTune.MaxSpeedY) {
            float sy = PiTune.MaxSpeedY / ay;
            if (sy < scale)
                scale = sy;
        }
    }

    if (scale < 1.0f) {
        *vx *= scale;
        *vy *= scale;
    }
}

/* 每轮方向系数（按实际安装方向标定 ±1，见 RobotConfig.h） */
static const int s_WheelDir[4] = { WHEEL_FL_DIR, WHEEL_FR_DIR, WHEEL_RL_DIR, WHEEL_RR_DIR };

/* 麦克纳姆逆解算：车体速度 → 四轮 RPM */
static void Chassis_MecanumCalc(float* rpm)
{
    float Lx = WHEEL_HALF_WHEELBASE_M;
    float Ly = WHEEL_HALF_TRACK_M;

    float v[4];
    v[0] = Chassis.Move.Vx - Chassis.Move.Vy - Chassis.Move.Wz * (Lx + Ly);    /* FL */
    v[1] = Chassis.Move.Vx + Chassis.Move.Vy + Chassis.Move.Wz * (Lx + Ly);    /* FR */
    v[2] = Chassis.Move.Vx + Chassis.Move.Vy - Chassis.Move.Wz * (Lx + Ly);    /* RL */
    v[3] = Chassis.Move.Vx - Chassis.Move.Vy + Chassis.Move.Wz * (Lx + Ly);    /* RR */

    for (int i = 0; i < 4; i++)
        rpm[i] = v[i] / (2 * PI * WHEEL_RADIUS_M) * 60.f * s_WheelDir[i]; //换算成rpm
}

/* 等比例限幅（保证方向不失真）。上限来自在线可调的 PiTune.MaxWheelRpm。 */
static void Chassis_WheelRpmLimit(float* rpm)
{
    float maxAbs = 0;
    float limit = PiTune.MaxWheelRpm;   /* 唯一来源：上位机 0x04 */
    for (int i = 0; i < 4; i++)
        if (fabsf(rpm[i]) > maxAbs)
            maxAbs = fabsf(rpm[i]);

    if (!(limit > 0.0f))
        limit = 0.0f;                   /* 上位机设 0 = 轮子锁 0 */

    if (maxAbs > limit) {
        float scale = limit / maxAbs;
        for (int i = 0; i < 4; i++)
            rpm[i] *= scale;
    }
}

#if CHASSIS_HEADING_ENABLE
/* 航向目标：手动模式下由转向指令积分得到，位姿模式下来自 POSE 指令 */
static uint8_t  s_HeadingValid  = 0;
static float    s_HeadingTarget = 0.0f;
static uint32_t s_HeadingTick   = 0;
#endif

/* 底盘停车（清内部状态；电机靠失能分支周期发的速度 0 平滑减速并锁轴） */
static void Chassis_Disable(void)
{
    Chassis.Move.Vx = 0;
    Chassis.Move.Vy = 0;
    Chassis.Move.Wz = 0;
    PID_Clear(&Chassis.HeadingPid);   /* 清航向 PID 积分，避免下次使能时残留 */
    PID_Clear(&Chassis.PosPidX);
    PID_Clear(&Chassis.PosPidY);
    PiCommand.ReturnHome = 0;         /* 失能时取消未完成的回零 */
    /* 失能边沿把位姿/航向目标一并作废：否则下次使能重新锁存航向时，
       TargetYawValid 还是 1，会把"上一次 POSE 的目标角度"当成当前要去的
       方向（手动转完再失能/使能，车会自己转回 yaw=0 就是这个原因）。 */
    PiCommand.PosTarget.Valid = 0;
    PiCommand.TargetYawValid = 0;
#if CHASSIS_HEADING_ENABLE
    s_HeadingValid = 0;               /* 下次使能重新锁存当前朝向，不往回拧 */
#endif
}

/* 航向 PID 初始化（度域：误差 ° → 输出 °/s） */
static void Chassis_HeadingPidInit(void)
{
    PID_InitStruct_t Param;

    Param.kP = 4.f;
    Param.kI = 0.1f;
    Param.kD = 0.f;
    Param.DeltaTime = CHASSIS_TASK_UPDATE_TICK * 0.001f;
    Param.DifferentialFreqDiv = 1;

    Param.CircleResolution = 360.0f;                          /* Yaw 量程 ±180°，过零走劣弧 */

    Param.MaxError = 180.0f;
    /* PID 自身不再卡 3 rad/s（那是旧的固件硬限，会把上位机调到 8 rad/s
       的设定悄悄压回 3）。这里放到调参合法范围之上，真正的限幅在控制循环里
       由 Chassis_Limit(..., PiTune.MaxSpeedW) 统一做。 */
    Param.MaxOutput = 20.0f * 180.0f / PI;  /* rad/s → °/s */
    Param.I_Max = 0.5f * 180.0f / PI;

    Param.DeadBand = 0.1f;
    Param.IntegralBand = 0.5f;

    PID_Init(&Chassis.HeadingPid, &Param);
}

/* 回零位置环初始化（世界系，米域：误差 m → 输出 m/s） */
static void Chassis_PosPidInit(void)
{
    PID_InitStruct_t Param;

    Param.kP = 2.0f;
    Param.kI = 0.0f;
    Param.kD = 0.0f;
    Param.DeltaTime = CHASSIS_TASK_UPDATE_TICK * 0.001f;
    Param.DifferentialFreqDiv = 1;

    Param.CircleResolution = 0;          /* 线性量，不用角度环绕 */
    Param.MaxError = 10.0f;              /* 最大误差 m */
    /* 同理：不再用 0.5 m/s 的固件硬限（上位机 max_vx 最大能调到 3 m/s，
       原来位置模式实际永远到不了 0.5 以上）。限幅统一在 Chassis_PoseControl
       里用 PiTune.MaxSpeedX/Y 做。 */
    Param.MaxOutput = 10.0f;
    Param.I_Max = 0.3f;
    Param.DeadBand = 0.0f;
    Param.IntegralBand = 1.0f;

    PID_Init(&Chassis.PosPidX, &Param);
    PID_Init(&Chassis.PosPidY, &Param);
}

/* 里程计更新：编码器整数计数差分 → 轮位移 → 麦轮正解 → 车体位移 → 世界系位置。
   位置用整数计数差分直接积分，不经速度/浮点中转，精度最高（1 计数 ≈ 3.76µm）。
   实际速度(Chassis.Vel / WheelRpm)另算，供阻尼/交叉校验用，不进位置累加。 */
static void Chassis_OdometryUpdate(void)
{
    static uint32_t s_OdomTick = 0;

    /* ---- OPS 在线维护：无论用不用它做里程计都要跑 ----
       这里负责判在线、发上电配置命令、锁存航向对齐；OPS_USE_FOR_ODOMETRY=0
       时只是不用它的位置，OPS_* 仍然可以在调试器里看，方便和编码器对比精度。 */
    Ops_Poll(HAL_GetTick());

    /* OPS 只接管位置；编码器差分、轮速和实际车速始终更新。
       不能在 OPS 在线时提前 return，否则轮速/车速会一直保留旧值。 */
    uint8_t opsPosition = 0;
#if OPS_USE_FOR_ODOMETRY
    opsPosition = Ops_GetPosition(&Chassis.Pos.X, &Chassis.Pos.Y);
#endif

    /* 首帧：等 4 轮都收到编码器反馈后再初始化差分基准，避免起始跳变 */
    if (!Chassis.OdomReady) {
        for (int i = 0; i < 4; i++)
            if (!ZdtMotor_IsOnline(&Chassis.Wheel[i])) return;
        for (int i = 0; i < 4; i++)
            Chassis.WheelLastCount[i] = Chassis.Wheel[i].Position.RawCount;
        s_OdomTick = HAL_GetTick();
        Chassis.OdomReady = 1;
        return;
    }

    /* 控制周期（5ms）比编码器回传周期（10ms）快：没有新数据的那一拍 dCount 恒为 0，
       按固定 dt 去算会把实际速度打成 0、下一拍再翻倍。所以只在真的收到新计数时积分，
       dt 取两次积分之间实际经过的时间；连续几拍都没有新数据再认为车停了。 */
    uint32_t now = HAL_GetTick();
    int32_t dCount[4];
    uint8_t fresh = 0;

    for (int i = 0; i < 4; i++) {
        dCount[i] = Chassis.Wheel[i].Position.RawCount - Chassis.WheelLastCount[i];
        if (dCount[i] != 0)
            fresh = 1;
    }
    if (!fresh) {
        if ((uint32_t)(now - s_OdomTick) >= 4 * ZDT_FEEDBACK_PERIOD_MS) {
            Chassis.Vel.Vx = Chassis.Vel.Vy = Chassis.Vel.Wz = 0.0f;
            for (int i = 0; i < 4; i++)
                Chassis.WheelRpm[i] = 0.0f;
        }
        return;
    }

    float dt = (now - s_OdomTick) * 0.001f;
    if (dt <= 0.0f)
        return;
    s_OdomTick = now;

    float L = WHEEL_HALF_WHEELBASE_M + WHEEL_HALF_TRACK_M;
    float dv[4];

    for (int i = 0; i < 4; i++) {
        Chassis.WheelLastCount[i] = Chassis.Wheel[i].Position.RawCount;
        Chassis.WheelRpm[i] = (float)dCount[i] * 60.0f / (65536.0f * dt);   /* 实际滚动 RPM */
        dv[i] = (float)dCount[i] * WHEEL_M_PER_COUNT * s_WheelDir[i];        /* 麦轮分量位移 m */
    }

    /* 麦轮正解：轮位移 → 车体位移/转角（系数为常数，位移级也线性成立） */
    float dx = ( dv[0] + dv[1] + dv[2] + dv[3]) * 0.25f;
    float dy = (-dv[0] + dv[1] + dv[2] - dv[3]) * 0.25f;
    float dtheta = (-dv[0] + dv[1] - dv[2] + dv[3]) / (4.0f * L);

    /* 实际车体速度（m/s, rad/s） */
    Chassis.Vel.Vx = dx / dt;
    Chassis.Vel.Vy = dy / dt;
    Chassis.Vel.Wz = dtheta / dt;

    /* 车体位移 → 世界系（IMU yaw 旋转），累加为里程计位置 */
    float yawRad = Imu.Yaw * PI / 180.0f;
    float cosY = cosf(yawRad);
    float sinY = sinf(yawRad);
    if (!opsPosition) {
        Chassis.Pos.X += dx * cosY - dy * sinY;
        Chassis.Pos.Y += dx * sinY + dy * cosY;
    }
}

// 位置闭环
static void Chassis_PoseControl(float targetX, float targetY)
{
    float yawRad = Imu.Yaw * PI / 180.0f;
    float cosY = cosf(yawRad);
    float sinY = sinf(yawRad);

    /* 世界系误差 → PID → 世界系速度 */
    PID_Calc(&Chassis.PosPidX, Chassis.Pos.X, targetX);
    PID_Calc(&Chassis.PosPidY, Chassis.Pos.Y, targetY);
    float vxWorld = Chassis.PosPidX.Output;
    float vyWorld = Chassis.PosPidY.Output;

    /* 世界系速度 → 车体系速度（旋转矩阵的逆） */
    Chassis.Move.Vx =  vxWorld * cosY + vyWorld * sinY;
    Chassis.Move.Vy = -vxWorld * sinY + vyWorld * cosY;

    /* 各向异性补偿：麦轮横移靠辊子摩擦，同样轮速下实际横移比前移慢，
       斜向行驶时"执行的机体速度"会被拧偏出弧线。这里按标定值把指令
       放大，让位置环看到的 plant 接近各向同性（手柄速度模式不受影响）。
       标定方法见 RobotConfig.h 的 CHASSIS_AXIS_GAIN_X/Y 注释。 */
    Chassis.Move.Vx /= CHASSIS_AXIS_GAIN_X;
    Chassis.Move.Vy /= CHASSIS_AXIS_GAIN_Y;

    /* 位置环输出同样受"运动最大速度"限制：上位机把限幅调小后，
       不管是摇杆速度模式还是自动导航的位置模式，都超不过去。
       按向量等比例缩放，保持斜向运动方向。 */
    Chassis_LimitVectorXY(&Chassis.Move.Vx, &Chassis.Move.Vy);

    /* 蓝牙回零到位判定：距离零点足够近则停车、清请求、清积分 */
    if (PiCommand.ReturnHome &&
        Chassis.Pos.X * Chassis.Pos.X + Chassis.Pos.Y * Chassis.Pos.Y <
            CHASSIS_RETURN_ARRIVED_M * CHASSIS_RETURN_ARRIVED_M)
    {
        Chassis.Move.Vx = 0;
        Chassis.Move.Vy = 0;
        PiCommand.ReturnHome = 0;
        PID_Clear(&Chassis.PosPidX);
        PID_Clear(&Chassis.PosPidY);
    }
}

void ChassisTask(void const* argument)
{
    uint32_t PreviousWakeTime = osKernelSysTick();

    /* ---- 初始化 4 轮电机（地址 1~4） ---- */
    ZdtMotor_Init(&Chassis.Wheel[0], ZDT_MOTOR_FL);
    ZdtMotor_Init(&Chassis.Wheel[1], ZDT_MOTOR_FR);
    ZdtMotor_Init(&Chassis.Wheel[2], ZDT_MOTOR_RL);
    ZdtMotor_Init(&Chassis.Wheel[3], ZDT_MOTOR_RR);

    /* ---- 配置 4 轮定时返回实时位置(0x36)，供里程计/位置闭环使用 ----
       电机每隔 ZDT_FEEDBACK_PERIOD_MS 主动上报一次位置，由 ZdtCan_RxCallback 解析后
       写入 Wheel[i].Position.Real（单位 °，多圈绝对值，65536=一圈）。
       车轮速度可对 Position.Real 差分得到：v = (Pos_now - Pos_last) / dt。 */
    for (int i = 0; i < 4; i++)
        ZdtCan_SetTimedReturn(Chassis.Wheel[i].Addr, 0x36, ZDT_FEEDBACK_PERIOD_MS);

    /* ---- 初始化载物盘舵机 ---- */
    Servo_Init(&Chassis.PlateServo, SERVO_PLATE_CH, SERVO_PULSE_MIN, SERVO_PULSE_MAX, SERVO_PLATE_INIT);

    /* ---- 初始化航向 PID ---- */
    Chassis_HeadingPidInit();

    /* ---- 初始化回零位置环 ---- */
    Chassis_PosPidInit();

    /* ---- 里程计位置清零 + 基准未初始化 ---- */
    Chassis.Pos.X = 0;
    Chassis.Pos.Y = 0;
    Chassis.OdomReady = 0;
    for (int i = 0; i < 4; i++)
        Chassis.WheelLastCount[i] = 0;

    /* ---- OPS 里程计（UART4，921600）----
       只改 UART4 的波特率/DMA/中断，再按 OPS_TIMEOUT_MS 判在线；
       上电配置（100Hz、位置清零、轮径）在 Ops_Poll 里等够 3s 自动发。 */
    Ops_Init();

    Chassis.isEnable = 0;

    while (1)
    {
        osDelayUntil(&PreviousWakeTime, CHASSIS_TASK_UPDATE_TICK);

        /* ---- 在线调参：版本变了才重装 PID，平时只有一次比较 ---- */
        Chassis_ApplyTune();
        Chassis_TuneEchoTick();

        /* ---- 云台的一次性单机帧（使能 / 解除堵转 / 位置回传配置）----
               云台任务只置请求，这里由全总线唯一的发送者发出去：如果云台任务自己
               发，会和本任务连发的广播抢 CAN1 的 3 个发送邮箱，广播丢一包整帧作废
               （底盘卡住），云台的单机帧也可能整条被挤掉（X 轴没反应）。 ---- */
        Gimbal_TxService();

        /* ---- 周期性重发 4 轮定时返回配置（1s 一次）：防止个别电机上电慢/漏收
               导致没有编码器反馈(0x36)。配置命令幂等，重复发无害。 ---- */
        {
            static uint32_t s_LastCfgTick = 0;
            if (HAL_GetTick() - s_LastCfgTick >= 1000) {
                s_LastCfgTick = HAL_GetTick();
                for (int i = 0; i < 4; i++)
                    ZdtCan_SetTimedReturn(Chassis.Wheel[i].Addr, 0x36, ZDT_FEEDBACK_PERIOD_MS);
            }
        }

        /* ---- 里程计：每拍都更新，失能时也跑 ----
           位置只在 Chassis_OdometryUpdate 里写，而 OPS 的在线判定/上电配置
           （SEND_TIME / POS_CLEAR / 轮径）也在它的 Ops_Poll 里。以前这一句放在
           使能分支后面，失能时被 continue 跳过：没接树莓派/手柄时 Enabled 恒 0，
           结果 OPS 永远不配置、Chassis.Pos 恒为 0（调试时看起来像"没数据"）。
           失能时跑里程计不会输出动力，只是维护位置和 OPS 链路。 */
        Chassis_OdometryUpdate();

        /* ---- 使能判定：单一使能状态 PiCommand.Enabled（手柄 start=使能 / B=失能，Pi 离线自主失能） ----
           失能不松轴：周期发 4 轮速度 0，走加速度曲线平滑减速并保持锁轴静止。 */
        if (PiCommand.Enabled)
        {
            if (!Chassis.isEnable) {
                for (int i = 0; i < 4; i++) {
                    ZdtCan_Enable(Chassis.Wheel[i].Addr, 1);
                    ZdtCan_ClearStall(Chassis.Wheel[i].Addr);   /* 刚使能：顺带清掉锁存的堵转保护 */
                }
            }
            Chassis.isEnable = 1;
        }
        else
        {
            if (Chassis.isEnable) {
                Chassis_Disable();   /* 使能→失能边沿：清 PID/回零，仅一次 */
            }
            Chassis.isEnable = 0;

            /* 失能：四轮广播每拍都发速度 0，云台三轴紧跟着各发一条 F6 速度 0，
               平滑减速并锁轴，电机侧保持使能不松轴。整车失能 = 7 个电机全部持续被压住。 */
            ZdtCan_MultiBegin(&s_MultiCtx);
            for (int i = 0; i < 4; i++)
                ZdtMotor_MultiAddSpeed(&s_MultiCtx, &Chassis.Wheel[i], 0);
            ZdtCan_MultiSend(&s_MultiCtx);
            Gimbal_SendAxisSpeedFrames();   /* 云台任务失能时已把 Rpm 压 0 */
            continue;
        }

        /* ---- 车体速度：树莓派(PI_CMD_VEL) 或 蓝牙摇杆(BLE_ApplyToCommand) → PiCommand.Vel ----
           上位机调参页的"运动最大速度 / 平移最大速度"在这里统一限幅，
           不管指令来自手柄、树莓派还是动作序列，都绕不过去。 */
        Chassis.Move.Vx = Chassis_Limit(PiCommand.Vel.Vx, PiTune.MaxSpeedX);
        Chassis.Move.Vy = Chassis_Limit(PiCommand.Vel.Vy, PiTune.MaxSpeedY);

#if CHASSIS_HEADING_ENABLE
        /* ---- 航向控制：目标航向 + 转向输入积分 ----
           目标航向 s_HeadingTarget 这样维护：
             · 位姿模式（PosTarget.Valid）：直接采用 POSE 指令里的目标航向；
             · 手动模式有转向输入（Wz≠0）：把 Wz 积分进目标航向 —— 推着转，
               松手就停在当前朝向（等价于"转到哪保持到哪"）；
             · 手动模式没转向输入：保持上次目标 → 走直线时自动纠偏。
           旧逻辑在手动模式下每周期把目标设成当前朝向，误差恒为 0，
           等于完全没有航向保持，手柄的 L2/R2 转向也会被吃掉。
           IMU 离线时清 PID 并放弃修正，免得拿陈旧角度把车转飞。 */
        if (Imu.LastOnlineTick != 0 &&
            (HAL_GetTick() - Imu.LastOnlineTick) < JY901S_OFFLINE_MS)
        {
            uint32_t Now = HAL_GetTick();
            float dt = (Now - s_HeadingTick) / 1000.0f;
            s_HeadingTick = Now;

            if (!s_HeadingValid)
            {
                /* 首次进入 / IMU 恢复：锁存当前朝向（或已有的 POSE 目标） */
                s_HeadingTarget = PiCommand.TargetYawValid ? PiCommand.TargetYaw : Imu.Yaw;
                s_HeadingValid = 1;
            }
            else if (PiCommand.PosTarget.Valid)
            {
                s_HeadingTarget = PiCommand.TargetYaw;
            }
            else if (fabsf(PiCommand.Vel.Wz) > 0.001f && dt < 0.5f)
            {
                s_HeadingTarget += PiCommand.Vel.Wz * dt * (180.0f / PI);   /* rad/s → °/s */
                while (s_HeadingTarget >  180.0f) s_HeadingTarget -= 360.0f;
                while (s_HeadingTarget < -180.0f) s_HeadingTarget += 360.0f;
            }

            PID_AngleCalc(&Chassis.HeadingPid, Imu.Yaw, s_HeadingTarget);
            Chassis.Move.Wz = CHASSIS_HEADING_YAW_DIR * Chassis.HeadingPid.Output * PI / 180.0f;   /* °/s → rad/s */
            Chassis.Move.Wz = Chassis_Limit(Chassis.Move.Wz, PiTune.MaxSpeedW);
        }
        else
        {
            PID_Clear(&Chassis.HeadingPid);
            Chassis.Move.Wz = 0;
            s_HeadingValid = 0;     /* IMU 恢复后重新锁存朝向 */
        }
#else
        Chassis.Move.Wz = PiCommand.Vel.Wz;   /* 手动自旋指令（原逻辑，宏关闭时生效） */
        Chassis.Move.Wz = Chassis_Limit(Chassis.Move.Wz, PiTune.MaxSpeedW);
#endif

        /* ---- 位置闭环：Pi 位姿目标(PosTarget.Valid) 或 蓝牙回零(ReturnHome) → 覆盖 Vx/Vy ---- */
        if (PiCommand.PosTarget.Valid)
            Chassis_PoseControl(PiCommand.PosTarget.X, PiCommand.PosTarget.Y);
        else if (PiCommand.ReturnHome)
            Chassis_PoseControl(0.0f, 0.0f);

        float rpm[4];
        Chassis_MecanumCalc(rpm);
        Chassis_WheelRpmLimit(rpm);

        /* 4 轮先走 0xAA 广播（一条帧，6 个 CAN 包，实测可用），
           云台三轴随后各发一条单机 F6 帧。同一个任务、同一条时间线，
           全总线仍然只有这一个发送者，云台任务只算不发。 */
        ZdtCan_MultiBegin(&s_MultiCtx);
        for (int i = 0; i < 4; i++)
            ZdtMotor_MultiAddSpeed(&s_MultiCtx, &Chassis.Wheel[i], rpm[i]);
        ZdtCan_MultiSend(&s_MultiCtx);
        Gimbal_SendAxisSpeedFrames();

        /* ---- 载物盘舵机 ---- */
        Servo_SetAngle(&Chassis.PlateServo, PiCommand.Plate);
    }
}
