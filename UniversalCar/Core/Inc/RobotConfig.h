#ifndef _ROBOT_CONFIG_H_
#define _ROBOT_CONFIG_H_

/**
 * @attention   采用UTF-8字符集编码
 * @brief       整车配置宏
 * @details     集中管理所有可调参数，调车只改这里
 */

/* ==================== 电机（ZDT Y42 闭环步进，CAN，Emm 固件） ==================== */

/* ZDT 扩展帧地址：1-4 底盘麦轮，6/7 升降/伸缩；5 仅用于旧 ZDT yaw */
enum
{
    ZDT_MOTOR_FL = 1,   /* 底盘 前左 */
    ZDT_MOTOR_FR = 2,   /* 底盘 前右 */
    ZDT_MOTOR_RL = 3,   /* 底盘 后左 */
    ZDT_MOTOR_RR = 4,   /* 底盘 后右 */
    ZDT_MOTOR_YAW = 5,  /* 云台旧 ZDT Yaw 旋转轴（达妙启用时不注册） */
    ZDT_MOTOR_LIFT = 6, /* 云台 Z 升降轴 */
    ZDT_MOTOR_EXTEND = 7, /* 云台 X 伸缩轴 */
};

/* 加速度档位（0-255）。Emm 固件曲线加减速公式：
     每隔 (256-acc)*50us 变化 1 RPM  =>  加速度 = 20000/(256-acc) RPM/s
   加速、减速、反向共用此档位，固件自动走曲线，无法分开设置。
   注意：急停命令 0xFE 不受此档位影响，永远是立即刹车。

   底盘和云台分开设（ZdtMotor.c 按 CAN 地址 1~4 / 5~7 自动选）：
     底盘要柔和起步、不顿挫；
     云台（位置环 + 视觉跟踪）要跟得紧，慢斜坡会变成跟随滞后。 */

/* 底盘轮（地址 1~4）
     0   : 不使用曲线，直接以设定速度启动（最猛）
     250 : 3333 RPM/s，0→300RPM 用 0.09s（底盘用会顿挫）
     222 :  588 RPM/s，0→300RPM 用 0.51s（当前值）
     156 :  200 RPM/s，0→300RPM 用 1.5s
     100 :  128 RPM/s，0→300RPM 用 2.3s */
#define ZDT_WHEEL_ACC       222

/* 云台三轴（地址 5~7）
     250 : 3333 RPM/s，0→500°/s(=83RPM) 用 25ms（当前值）
     240 : 1250 RPM/s，0→500°/s 用 67ms
     222 :  588 RPM/s（和底盘共用时的旧值，视觉跟踪会明显滞后）
     0   : 不使用曲线，瞬时到目标速度（最跟手，但起步/换向有冲击） */
#define ZDT_GIMBAL_ACC      245

/* 电机失联判定阈值（无任何反馈视为离线） */
#define ZDT_OFFLINE_MS      200

/* 电机编码器反馈周期（ms）：底盘 4 轮定时返回实时位置(0x36)的间隔，用于里程计/位置闭环。
   值越小反馈越密、速度估计越准，但 CAN 总线占用越高（当前 1 Mbps 下 6 路 ZDT
   各 100Hz + 达妙 200Hz 回传仍有余量）。
   本轮改版把云台三轴的指令从 0xAA 广播改成单机帧、底盘也降到 100Hz，总线腾出了余量，
   先统一用 10ms=100Hz：4 轮 + 2 轴 ZDT 6 路反馈 + 达妙 = 当前组合。
   里程计位置用 RawCount 差分积分、与反馈疏密无关、仍然精确；先按 10ms 跑，稳定后再提频率。 */
#define ZDT_FEEDBACK_PERIOD_MS  10

/* ==================== 底盘（麦克纳姆 X 布局） ==================== */

#define WHEEL_RADIUS_M          0.039f  /* 轮半径 m（实测直径 78mm；精确标定用 scripts/calibrate_wheel.py 反算） */
#define WHEEL_HALF_WHEELBASE_M  0.1075f /* 半轴距 m = 前后轮距 21.5cm / 2（实测）
                                           ⚠ 影响旋转项：麦轮逆解算 Wz·(Lx+Ly) 和里程计 dθ。
                                           配错会让"发多少转多少"差出几十个百分点 */
#define WHEEL_HALF_TRACK_M      0.11f   /* 半轮距 m = 左右轮距 22cm / 2（实测） */

/* 位置环 前进/横移 方向增益补偿（各向异性补偿）。
   麦轮横移靠辊子摩擦，同样轮速下实际横移比前移慢（实测约 5~15%，辊子角
   偏离 45° 也会体现为这个偏差）。不补偿时，斜向行驶的速度向量被拧偏 →
   走弧线收进目标；补偿后位置环看到的 plant 各向同性。
   标定法（手柄速度模式）：0.2m/s 前移 1m 计时 t_x；0.2m/s 横移 1m 计时 t_y；
   AXIS_GAIN_Y ≈ t_y / t_x（横移慢 → 比值 > 1）。
   只作用于位置环输出；手柄速度模式保持原始手感。 */
#define CHASSIS_AXIS_GAIN_X     1.00f
#define CHASSIS_AXIS_GAIN_Y     1.00f

/* 底盘速度/轮速限幅**没有宏**：唯一来源是上位机调参页
   （PiTune.MaxSpeedX/Y/W / MaxWheelRpm，tune id 0x01~0x04）。
   PiComm_TuneReset() 里给的上电初值只在树莓派连上之前有效；
   上位机一上线就会把存档里的值整份重发覆盖。想改限幅请改调参页，别在这里加宏。 */

/* 每轮转向系数（按安装方向标定 ±1）：单轮发正速度时车应"前进"，反向取反 */
#define WHEEL_FL_DIR    1
#define WHEEL_FR_DIR   -1
#define WHEEL_RL_DIR    1
#define WHEEL_RR_DIR   -1

/* ==================== 舵机（3 个，均 180°） ==================== */

#define SERVO_GRIPPER_CH    TIM_CHANNEL_1   /* 夹爪     TIM3_CH1 / PA6 */
#define SERVO_PLATE_CH      TIM_CHANNEL_2   /* 载物盘   TIM3_CH2 / PA7 */
#define SERVO_CAM_CH        TIM_CHANNEL_3   /* 摄像头   TIM3_CH3 / PB0 */

#define SERVO_TRAVEL        180.0f
#define SERVO_PULSE_MIN     500     /* 0°   脉宽 us */
#define SERVO_PULSE_MAX     2500    /* 180° 脉宽 us */

/* 上电初始角度 */
#define SERVO_GRIPPER_INIT  100.0f
#define SERVO_PLATE_INIT    180.0f
#define SERVO_CAM_INIT      90.0f

/* ==================== 补光灯（LED PWM 调光） ==================== */

#define LED_PWM_CH       TIM_CHANNEL_1   /* 补光灯  TIM2_CH1 / PA5 */
#define LED_BRIGHT_MAX   100.0f          /* 亮度满量程 % */

/* ==================== 云台 ==================== */

/* 云台电机总开关：0 = 完全不碰 5/6/7（云台整个没装时用）。
   装好云台后置 1，再按轴单独开关下面的 GIMBAL_YAW_INSTALLED。
   没装的轴一条帧都不发——向空地址发的帧无 ACK，会抬高 TEC、白占 3 个发送邮箱。 */
/* 三轴空间限位。先从 tools/gimbal 导出实测 GimbalGeometry.h，见 docs/云台限位规划.md。 */
#ifndef GIMBAL_GEOMETRY_GUARD
#define GIMBAL_GEOMETRY_GUARD 0
#endif
#define GIMBAL_MOTOR_INSTALLED   1

/* Yaw 轴（地址 5）是否已装。三轴现在全部安装，置 1。
   ⚠️ 电机侧地址必须和本文件的枚举一一对应，改完 ID 要整车上电重启：
        Yaw = 地址 5，Lift（Z 升降）= 地址 6，Extend（X 伸缩）= 地址 7。
      两个电机绝不能共用同一个地址（会同时动作、无法单独控制）。 */
#define GIMBAL_YAW_INSTALLED     1

/* ==================== 云台 Yaw：达妙 DM4310（可选） ==================== */
/* 1 = yaw 轴用达妙 4310（标准帧 MIT 模式），0 = 仍用 ZDT（地址 5，扩展帧）。
   改完要重新编译烧录。lift / extend 不受影响，一直是 ZDT。

   ⚠️ 共用一条 CAN 总线是安全的：
       ZDT 走扩展帧（29 位 ID），达妙走标准帧（11 位 ID），是不同的 ID 空间，
       硬件层面不会互相覆盖。接收侧在 can.c 里按 IDE 位分流。

   ⚠️ 电机侧要先在达妙上位机里配好：控制模式 = MIT，CAN 波特率 = 1M，
      电机 ID = 下面 DM_YAW_CAN_ID，Master ID = DM_YAW_MASTER_ID。
      换完电机第一次上电，要在上位机里把当前位置设成零点（或用 DMMotor_SetZero），
      然后整车上电，让云台任务重新锁存软件 0 点。 */
#define GIMBAL_YAW_USE_DM        1

#define DM_YAW_CAN_ID            1     /* 控制帧 ID = 电机 ID（MIT 模式） */
#define DM_YAW_MASTER_ID         0      /* 回传帧 ID（电机里配的 Master ID） */

/* MIT 参数。云台位置环在 F407 软件里做（输出 °/s），所以这里用"速度源"用法：
   Kp = 0（不参与位置），Kd 当速度环增益，TorqueFF = 0。
   Kd 太小跟不动、太大会抖；负载大就往上加，先 0.5~1.0 试。 */
#define DM_YAW_KP                0.0f
#define DM_YAW_KD                0.8f

/* MIT 映射范围（DM4310 V1.1）。换 4310P / V1.2 或别的型号要按手册改。
   ⚠️ P_MAX = 12.5 rad = 716°：yaw 轴的角度（相对 0 点）必须留在这个范围里，
      超了会被限幅、位置反馈也会翻转。 */
#define DM_YAW_P_MIN             (-12.5f)
#define DM_YAW_P_MAX             ( 12.5f)
#define DM_YAW_V_MIN             (-30.0f)
#define DM_YAW_V_MAX             ( 30.0f)
#define DM_YAW_T_MIN             (-10.0f)
#define DM_YAW_T_MAX             ( 10.0f)

/* 达妙 MIT 模式没有内部加减速曲线（ZDT 的 F6 帧有 acc 字节，达妙没有），
   所以加减速在 F407 里用软件限：每 5ms 最多变这么多 °/s²。
   这就是"梯形曲线的斜坡段"，配合 GimbalTask 里的刹车曲线一起用。
     3000 °/s²：0→120°/s 用 40ms，够快、起步不冲
     6000 °/s²：视觉跟随更跟手，但起步冲击明显
     1000 °/s²：很柔和，位置移动会明显变慢 */
#define DM_YAW_ACC_DEG_S2        3000.0f

/* 达妙 yaw 的"正速度 → 位置反馈变大"符号，只用于软限位判断。
   装好后手动推一下：正速度让角度变大就填 +1，变小填 -1。
   填反的表现和 ZDT 一样：顶到限位后往回拨不动、往越界方向反而能动。 */
#define DM_YAW_CMD_SIGN          (1.0f)

/* 三轴软限位（相对「0 点」的角度，单位 °），往越界方向推不发速度，防止撞结构。
   云台任务在每轴第一次收到位置反馈时先锁存一个临时 0 点；把轴摆到固定位后，
   树莓派面板或上位机发 PI_CMD_GIMBAL_ZERO 把此刻位置改成 0 点，所以这里的 ± 值
   就是"相对固定位"的行程。下面是出厂默认值（实测行程）：
     Extend（X 伸缩，地址 7）：行程 1160° → ±580°
     Lift  （Y 升降，地址 6）：行程 1750° → ±875°
     Yaw   （旋转，地址 5）  ：行程未量，先给 ±1000° 兜底。
   ⚠️ 正常运行不用改这里：树莓派面板节点会在开机示教时、上位机在 PID 页标定时，
      把限位通过 PI_CMD_GIMBAL_LIMIT 下发，运行时值以下发的为准（见 PiComm.h /
      GimbalTask.c）。两边改的是同一份限位，谁最后下发谁生效。
      这组宏只是"从没下发过限位"时的兜底。
   云台电机本身只有速度模式，位置环在 GimbalTask 里做；限位靠"相对 0 点的位置 + 运动方向"
   在速度指令上掐掉。 */
#define GIMBAL_YAW_MIN      -182.0f
#if GIMBAL_YAW_USE_DM
/* 达妙 MIT 位置映射只有 ±12.5 rad = ±716°，超过就被限幅、反馈也会翻转，
   所以兜底限位保守设为 700°。正常情况下限位由树莓派示教下发，这里只是兜底。 */
#define GIMBAL_YAW_MAX      700.0f
#else
#define GIMBAL_YAW_MAX      800.0f
#endif
#define GIMBAL_LIFT_MIN      -990.0f
#define GIMBAL_LIFT_MAX       575.0f
#define GIMBAL_EXTEND_MIN    -420.0f
#define GIMBAL_EXTEND_MAX     678.0f

/* 云台位置环输出速度**没有宏**：唯一来源是上位机调参页
   （PiTune.GimbalYawSpeed/LiftSpeed/ExtSpeed，tune id 0x14~0x16），
   运行中改完立即生效（Gimbal_SyncSpeedLimit）。这里的到位死区是行为参数，不是限幅。 */
#define GIMBAL_POS_DEADBAND_DEG      0.5f

/* 轴指令方向符号（+1 / -1）：把"下发速度的正方向"换算到"编码器位置增大的方向"。
   +1 = 正速度指令让位置反馈变大（Lift / Extend 属于这种，实车已验证）。
   -1 = 正速度指令让位置反馈变小（编码器计数方向和电机转向相反，Yaw 就是这种）。
   ⚠️ 只影响限位判断，不改电机实际转向：限位执行的是"这一拍的速度是往里推还是往外拉"，
      所以必须先把速度换到编码器坐标里再比。符号填反的表现是
      "顶到限位后，往回拨不动，继续往越界方向反而能动"——哪个轴出现就把哪个轴改号。
   示教出来的最小/最大点仍然是编码器原始坐标，不需要跟着改。 */
#define GIMBAL_YAW_CMD_SIGN     (-1.0f)
#define GIMBAL_LIFT_CMD_SIGN     1.0f
#define GIMBAL_EXTEND_CMD_SIGN   1.0f

/* 软限位提前减速：朝限位方向运动时按 v <= sqrt(2*a*(剩余距离-margin)) 限制速度，
   不再在距限位固定 5° 处把满速直接清零，减少冲击/过冲。
   a 取不大于该轴实际可用的最大减速度（速度限幅改大后要复核）；
   margin 是硬停止余量（°），保留原来的 5°，反馈延迟/制动距离由它兜底。 */
#if GIMBAL_YAW_USE_DM
#define GIMBAL_YAW_LIMIT_DECEL_DEG_S2      DM_YAW_ACC_DEG_S2
#else
#define GIMBAL_YAW_LIMIT_DECEL_DEG_S2      6000.0f
#endif
#define GIMBAL_LIFT_LIMIT_DECEL_DEG_S2       6000.0f
#define GIMBAL_EXTEND_LIMIT_DECEL_DEG_S2     6000.0f
#define GIMBAL_LIMIT_STOP_MARGIN_DEG         5.0f

/* ==================== 树莓派链路（无线） ==================== */
/* 上行：树莓派 --BLE--> F407（USART2 / PA2 PA3，二进制 PiComm 帧）
   下行：F407 --LoRa--> 树莓派（UART4 / PC10=TX PC11=RX，只发不收） */
#define BLE_UPLINK_ENABLE    0      /* 1=USART2 作为 PiComm 指令上行 0=关闭 */
#define LORA_DOWNLINK_ENABLE 0      /* 1=UART4 作为 PiComm 遥测下行 0=关闭（回落 USART6 有线） */
/* 必须与两块 LoRa 模组的串口波特率一致（本项目实测 115200）。
   ⚠️ 改这个宏之后，如果再从 CubeMX 重新生成代码，usart.c 里那行会被 .ioc 的值覆盖回去，
   所以 .ioc 的 UART4.BaudRate 必须同步改（当前已设为 115200）。 */
#define LORA_UART_BAUD       115200

#define PI_CMD_TIMEOUT_MS   500     /* 超过此时长收不到指令 → 底盘停车、云台保持 */

/* ==================== OPS 里程计（Odom1_lite，UART4） ==================== */
/* 接线：OPS TX → PC11(UART4_RX)，OPS RX → PC10(UART4_TX)，必须共地，
   OPS 用独立 5V。电平按 3.3V 处理。
   ⚠️ 占用 UART4（原来给 LoRa 下行用），所以 LORA_DOWNLINK_ENABLE 必须为 0；
      两个同时打开会在 Ops.c 里编译报错。 */
#define OPS_UART_BAUD          921600   /* OPS 固定 921600 8N1，改不了 */
#define OPS_USE_FOR_ODOMETRY   1        /* 1=底盘里程计位置改用 OPS；0=回到编码器积分 */
#define OPS_TIMEOUT_MS         300      /* 这么久没有遥测帧 → 判离线，自动回退编码器 */
#define OPS_SEND_PERIOD_MS     10       /* 遥测周期：10=100Hz，20=50Hz */
#define OPS_WHEEL_DIAMETER_MM  48       /* OPS 测量轮直径（40~55），5m 直线实测微调 */

/* OPS 安装位置相对车体旋转中心（车体系，mm）：+X 车头、+Y 车左。
   OPS 输出的是 OPS 模块自身的全局位置；模块装偏时，原地自转会让 OPS 位置
   绕旋转中心画圆。Ops_GetPosition 用当前车头朝向 Imu.Yaw 把这个随车旋转的
   偏置反算掉，底盘里程计得到的是车体旋转中心。0/0 = OPS 就在旋转中心。
   标定：原地自转 360°，OPS 原始 X/Y 轨迹的圆心就是旋转中心；把圆心到
   某帧 OPS 位置的向量按该帧车头方向投到车体系，即 (dx, dy)。
   方向/轮径先按 OPS_SWAP_XY / OPS_X_SIGN / OPS_Y_SIGN 调好，再标这个。 */
#define OPS_MOUNT_X_MM         0.0f
#define OPS_MOUNT_Y_MM         0.0f

/* 安装方向标定：先看"车往前开 1m"时 OPS 的哪个字段在涨、涨多少。
   - 涨的是 Y 而不是 X → OPS_SWAP_XY 置 1
   - 字段数值为负 → 对应 SIGN 改 -1
   - 原地逆时针转 90°，看 RawYaw 变大还是变小 → 反了就 OPS_YAW_SIGN 改 -1
   这三个量只影响"OPS 世界系长什么样"，航向对齐（Ops.YawOffsetDeg）会自动
   把它旋到 IMU 的坐标系里，所以改完不用重新标定别的东西。 */
#define OPS_SWAP_XY            0
#define OPS_X_SIGN             (1.0f)
#define OPS_Y_SIGN             (1.0f)
#define OPS_YAW_SIGN           (1.0f)

/* 遥测频率（USART6 115200，11.52 字节/ms）：
     里程计 17B × 50Hz ≈ 850B/s
     云台位置 13B × 20Hz ≈ 260B/s
     状态 10B × 5Hz     ≈  50B/s
   合计约 1.2kB/s，占用约 10%，余量充足。
   里程计 50Hz 是上位机位置闭环/状态机的采样依据；云台位置只给状态屏和限位示教看，
   20Hz 足够，频率再高只会让阻塞式发送占用接收任务更多 CPU。 */
#define PI_RPT_FREQ_HZ          50   /* 里程计回传频率 */
#define PI_GIMBAL_RPT_FREQ_HZ   20   /* 云台三轴位置回传频率 */
#define PI_STATUS_FREQ_MS       200  /* 状态回传周期（5Hz） */

/* ==================== 陀螺仪选型（USART3，两种模组都用 115200） ====================
   1 = MSPM0G3507 + XV7011 单轴(Z)模组（新；上电自动把输出率提到 200Hz）
   0 = JY901S 九轴（旧；输出率取决于模块自身配置，默认 ~10Hz）
   接线：M0 模组 TX→PB11(USART3_RX)，RX→PB10(USART3_TX)；切回 JY901S 时模块需已用维特工具改成 115200。
   切换只改这一个宏，重新编译烧录。 */

#define IMU_USE_MSPM0       1

#define JY901S_OFFLINE_MS   200     /* 陀螺仪失联判定（两种模组通用） */

/* ==================== 旧版小程序蓝牙遥控（USART2，已停用） ==================== */
/* 这个是早期的微信小程序文本协议（[joystick,...]）。现在 USART2 已经用作
   BLE_UPLINK_ENABLE 的二进制 PiComm 上行，两者互斥：BLE_UPLINK_ENABLE=1 时本开关无效。 */

#define BLE_CONTROL_ENABLE  0       /* 1=启用小程序文本协议 0=关闭 */

#define BLE_OFFLINE_MS      500     /* 小程序蓝牙失联判定（遥控包频率低，阈值放宽） */

/* ==================== 调试输出（USART1） ==================== */

#define DEBUG_HEAD          0x55AA55AA
#define DEBUG_TAIL          0xAA55AA55
#define DEBUG_VALUE_NUM     12      /* 每帧 float 数量，可改 */

#endif
