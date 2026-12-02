#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""运动规划节点 = 任务状态机（执行一段"指令序列"）。

================ 大白话：这个节点在干什么 ================

比赛要做的动作（读码、走、转、抓、放……）本质就是一条一条"动作指令"按顺序执行。
这个节点就是那个"执行器"：它读一份指令序列（JSON），一条一条往下做，
每做一条之前先等上一条"到位"，全部做完就停下。

它不自己算"车该往哪走、转向多少"——那是上位机/你在赛前编辑好的。
它只负责：
  1. 把"前进 0.5 米"翻译成世界系里的一个目标点 (x, y) + 目标朝向；
  2. 把目标点通过 /cmd_pose 发给 F407（位置闭环、航向闭环在 F407 上跑）；
  3. 读 /odom 里程计，判断"到了没"，到了就执行下一条。

指令序列的格式（JSON）。相对指令最直观，执行时自动累计成绝对位姿：

  move     {"cmd":"move",   "dist_m":0.5}      前进(负=后退)
  strafe   {"cmd":"strafe", "dist_m":0.3}      横向平移(正=左)
  turn     {"cmd":"turn",   "deg":90}          原地转(正=逆时针/左转，负=右转)
  goto     {"cmd":"goto",   "x_m":1.2, "y_m":-0.3, "yaw_deg":45}
                                               绝对位姿(里程计世界系，米/度)。
                                               雷达地图导航就用它：上位机把规划出的
                                               场地路点换算成里程计坐标后下发
  gimbal   {"cmd":"gimbal", "yaw_deg":-30, "lift_deg":50}  云台三轴绝对角(可缺省)。
           默认阻塞到三轴都进 ±tol_deg（默认 2°）才执行下一条——后面通常
           紧接着开摄像头/合夹爪，云台没到就开拍会拍空。可选字段 tol_deg /
           timeout_ms 覆盖默认值；确需"发了就走"时写 "wait": false。
           超时只报警，不中断整个序列。
  gimbal_yaw  {"cmd":"gimbal_yaw",  "delta_deg":5}   单轴相对微调：在当前角度上加减，
  gimbal_lift {"cmd":"gimbal_lift", "delta_deg":-20} 只动一个轴。起算点是 /gimbal_state
  gimbal_ext  {"cmd":"gimbal_ext",  "delta_deg":30}  的实测角——所以 color_pick 刚把
                                                     云台跟到物料上方、不知道 yaw 具体
                                                     多少时，直接写 "再降 20°" 就行。
           阻塞到该轴实测角进入 ±tol_deg（默认 2°）才执行下一条，所以后面
           不用再加 delay。可选字段 tol_deg / timeout_ms 覆盖默认值；
           超时只报警不中断整个序列。参数见 gimbal_arrive_tol_deg /
           gimbal_arrive_timeout_s。
  gripper  {"cmd":"gripper","deg":45}          夹爪舵机
  plate    {"cmd":"plate",  "deg":90}          载物盘舵机
  cam      {"cmd":"cam",    "deg":0}           相机舵机
  enable   {"cmd":"enable", "en":true}         使能/失能电机
  delay    {"cmd":"delay",  "ms":1000}         原地等多少毫秒
  init     {"cmd":"init", "x_m":0.0, "y_m":0.0, "yaw_deg":180}
           直接把里程计写成给定值：执行瞬间车所在的物理位置 = (x,y,yaw)。
           发 /set_odom，由 f407_bridge 改偏移（不改 F407 固件），/odom 下一帧
           就变成目标值；确认生效后才继续。yaw_deg 可省略 = 保持当前航向。
           放在发车/启停区，用已知的起点 odom 清掉累计漂移。失败/超时（默认 3s）
           会按实际里程计继续，不中断序列。
  calibrate{"cmd":"calibrate","x_m":-2.169,"y_m":1.061}
           圆环工位视觉矫正：vision_node 的 calibrate 业务识别三圆环，小步驱动底盘把
           中间环对到标定基准，对准后通过 /set_odom 把里程计写成给定值——清除
           累计里程计误差。x_m/y_m 是【车体对准后应处的里程计坐标】（米），不是
           圆环自身的坐标。可选 "yaw_deg": 180：写就把校准后车体航向一并锚定（里程计系，
           度），不写就沿用 calibrate.json 的 align_yaw_deg（空 = 只修位置不修
           航向）。显式写 "yaw_deg": "" 可强制不修航向、覆盖 JSON 里的值。
           失败/超时就跳过这一条，不中断任务。
  comment  {"cmd":"comment","text":"..."}      注释，什么都不做

  ===== 复杂动作（本次新增，给节点动作序列用） =====

  script   {"cmd":"script", "program":"python3", "args":"vision/main.py --device /dev/video0",
            "cwd":"/home/pi/vision", "wait":true, "timeout_s":120}
           启动任意程序。wait=false 时只启动、不等退出（适合常驻的视觉窗口）。
  align    {"cmd":"align", "program":"python3", "args":"align.py", "timeout_s":30,
            "result_file":"/tmp/align.json"}
           视觉矫正：跑完程序后读它输出的 JSON（stdout 最后一行，或 result_file），
           形如 {"dx_m":0.012,"dy_m":-0.008,"dyaw_deg":1.5}，在当前目标位姿上叠加
           修正量并重新下发，然后等车到位。程序没输出 JSON 就跳过，不中断任务。
  vision_pick {"cmd":"vision_pick", "program":"python3", "args":"pick.py", ...}
           先跑视觉程序，读它输出的 {"yaw_deg":..,"lift_deg":..,"extend_deg":..}
           （缺省字段沿用下面 pick 的默认值），随后自动执行一次 pick 抓取宏。
  color_pick {"cmd":"color_pick", "color":"1"}
           按颜色跟随：视觉程序用 /cmd_gimbal_vel 把物料对到目标像素，只跟随不抓取。
           对中后不做任何补偿，跟踪结果就是最终落点；要偏一点就直接改目标像素
           （--target-x/--target-y 或 track_pid.json 的 target_x/target_y）。
           lift 仍按物料高度自己在序列里补（高度不固定，视觉不做）。
           color 也可以写 "open" / "close"：视觉程序改成常驻进程（--server），
           open 只点火预热（不阻塞，车没到工位时先跑），N 只发一行请求，
           close 释放摄像头。连抓多种颜色只付一次启动时间。
           可写 "still_time":0 覆盖 vision_still_time_s（先等物料静止多久再跟随）。
  vision_put {"cmd":"vision_put", "ring":0, "target_x":640, "target_y":360}
           盲放到大概位置之后的视觉闭环（阻塞）：跑 vision/vision_put_align.py，
           用圆环工位检测找到环心，再用 /cmd_gimbal_vel 把环心推到 target 像素。
           因为摄像头和夹爪相对位置固定，"环心落在目标像素"就等于"夹爪正对环心"，
           所以不需要识别物料。ring=0 取离目标像素最近的环（也可以写 1~3）。
           程序先确认云台已经走到盲放位置（0.2s 不动），然后直接发速度——
           F407 收到非零速度帧会立即顶掉位置保持，不用等那 3s。整段就是
           "臂到位 + 视觉对中"的时间。返回 JSON 后状态机继续往下走，
           并把对中后的角度锁回位置模式。
           可选闭环起点：yaw_deg/lift_deg/extend_deg 写盲放三轴值，
           use_last=1 时优先用该工位上次成功的最终位姿起跑（use_last=0
           只用输入值）；pose_key 区分工位，不写按输入三元组自动生成。
           成功后的最终位姿会写到 ~/.ros/vision_put_poses.json。
  track_debug {"cmd":"track_debug", "color":"1"}
           纯调参（阻塞）：一直跟随该颜色，永远不判"对中完成"，直到点■停止 /
           超时 timeout_s（默认 600s）。视觉端每秒重读 config/track_pid.json，
           上位机 PID 页拖动滑块后 1 秒内生效，画面左上角实时显示 STEP/TRACK。
  place_tray {"cmd":"place_tray", "yaw_deg":650, "lift_deg":-980, "extend_deg":248}
           放到载物盘：yaw/lift 开始转的同时把 ext 收到 place_tray_retract_extend_deg
           （ext 行程短、可调得快，几百毫秒收完，剩下的转动全程力臂都短 → 带料
           不抖）；yaw 预计只剩 place_tray_extend_lead_s 秒时就提前把 ext 伸出去，
           两者差不多同时收工。抓完料停在哪都能跑。
  pick     {"cmd":"pick", "yaw_deg":0, "lift_deg":-40, "safe_lift_deg":0,
            "extend_deg":150, "gripper_open":120, "gripper_close":35, "settle_ms":800}
           抓取宏：张开夹爪 → 云台到安全位 → 降到抓取位 → 等稳定 → 夹紧 → 抬起。
  place    参数同 pick，动作反过来：到安全位 → 降下 → 张开 → 抬起。

坐标约定：车正前方为 +x，左侧为 +y，逆时针为正。和 F407 的里程计/陀螺仪一致。
align 的修正量也在这个里程计世界系里（米 / 度）。

================ 动作执行策略：先走到位，再原地转向 ================

F407 的位置环和航向环是同时收敛的：一个 POSE 帧里同时给 (x, y, yaw)，
车会一边平移一边转。麦轮边走边转时轮子打滑，里程计（车体位移按 IMU yaw
旋转到世界系）误差会明显变大。

所以走 / 去某点分两段执行：
  1. 行进段：目标位置 = 终点，目标朝向 = **出发时的当前朝向**。车头锁住、
     只平移（全向底盘可以直接横移），不旋转 → 里程计干净。
  2. 到点后按 turn_settle_s 停稳，再把目标朝向改成终点要求的 yaw，
     原地转向到位；还要连续 turn_hold_s 稳定在容差内才允许走下一步。
中间的航点（goto 带 arrive_yaw=false）只走第 1 段：一路保持出发朝向，
既不在半路转，也不等朝向，直到最后一个航点才原地转。
"""

import json        # 解析/生成 JSON（指令序列就是 JSON）
import math        # 三角函数、弧度换算
import re          # 任务码占位符 $b1c1$ 解析
import os          # 展开路径里的 ~ 和环境变量
import queue       # 子程序输出用后台线程读，避免阻塞状态机
import shlex       # 把 "程序 参数" 拆成 argv
import subprocess  # 动作序列里"启动一个程序"（视觉脚本等）
import threading   # 读子程序 stdout 的线程
import time        # 超时判断

import rclpy
from rclpy.node import Node
from car_interfaces.msg import Pose2D               # 平面位姿：x, y, theta(弧度)，自定义消息
from geometry_msgs.msg import Twist                # 底盘速度（旋转扫描用：恒速转）
from nav_msgs.msg import Odometry                  # 里程计消息
from std_msgs.msg import Bool, Float32MultiArray, String


class MotionPlannerNode(Node):
    def __init__(self):
        super().__init__('motion_planner')   # 节点名

        # ---- 可调参数 ----
        # 到位判定阈值：位置误差 < 2cm，朝向误差 < 0.05rad(约3°)
        self.declare_parameter('arrive_tol_xy', 0.02)     # 米
        self.declare_parameter('arrive_tol_yaw', 0.05)    # 弧度
        # 单个走/转/去指令最多等多久。到位判据很严（2cm/3°），F407 超调后
        # 可能来回摆很久；不设上限的话状态机会永远卡在这一条。
        self.declare_parameter('arrive_timeout_s', 20.0)  # 秒
        # 位置到位后、原地转向前的停稳时间：让底盘先把平移速度收干净，
        # 避免"还在往前滑的时候开始转"带偏位置。
        self.declare_parameter('turn_settle_s', 0.3)      # 秒
        # 转向到位后的确认时间：必须连续这么久都在容差内，才允许开始下一条
        # （否则车还有角速度、或 odom 噪声恰好扫过容差，就会"没转到位就开走"）。
        self.declare_parameter('turn_hold_s', 0.3)        # 秒
        # gimbal_yaw/lift/ext 单轴相对微调的"到位"判据：/gimbal_state 的实测角
        # 与目标的偏差落进 ±tol 就放行下一条；最多等 timeout 秒，超时只报警
        # 不中断（和 calibrate 一样，单条失败不毁整个任务）。
        self.declare_parameter('gimbal_arrive_tol_deg', 2.0)
        self.declare_parameter('gimbal_arrive_timeout_s', 2.5)
        # 绝对 gimbal 指令的默认等待上限。大角度（比如 yaw 走几百上千度）
        # 用 2.5s 根本到不了，超时就会在云台还在转的时候开始下一条。
        self.declare_parameter('gimbal_abs_arrive_timeout_s', 20.0)
        # 云台位置目标续命：F407 只把 /cmd_gimbal 目标保持 3s，过期就退回速度模式
        # 把云台停下。序列的最后一条 gimbal 指令后面没有别的指令了，若序列一结束
        # 就停止重发，云台只走 3s 就会停在半路。这里在目标下发后继续按 0.5s 重发，
        # 直到三轴都进入容差（或超过 keepalive_s 的安全上限）。
        self.declare_parameter('gimbal_keepalive_s', 30.0)
        self.declare_parameter('gimbal_keepalive_tol_deg', 2.0)
        # 状态机推进频率（Hz）。位姿重发、到位判断、指令切换都在这个节拍上。
        # 和 F407 的云台位置回传同频即可（RobotConfig.h: PI_GIMBAL_RPT_FREQ_HZ=50），
        # 比回传更快只会重复看到同一个角度。vehicle.yaml 里设成 50。
        self.declare_parameter('tick_hz', 10.0)
        # 启动时自动加载的序列文件路径（空 = 不加载，等上位机下发）
        self.declare_parameter('sequence_file', '')
        # 视觉程序的默认位置：动作序列里的 script / align / vision_pick 没写
        # program 时就用这里，方便整机换目录时只改一处。
        self.declare_parameter('vision_program', '')
        self.declare_parameter('vision_args', '')
        self.declare_parameter('vision_cwd', '')
        # color_pick 开始跟随前先等物料静止多久（秒）。转盘会停一下 → 0.3 够用；
        # 物料一直在动、或者想尽快出第一条云台指令 → 设 0（检测到就追）。
        self.declare_parameter('vision_still_time_s', 0.3)
        self.declare_parameter('script_timeout_s', 60.0)
        # ---- 旋转扫描（spin_scan 指令）----
        # 角速度：慢转才能把点云扫准。D6 是 10Hz，30°/s 时一帧内车已转过 3°，
        # 3m 处横向错 ~157mm；60°/s 翻倍。想快就用指令里的第 2 个参数单独覆盖。
        self.declare_parameter('spin_scan_speed_dps', 30.0)
        # 到位容差（度）：转够 目标±容差 就停。F407 那边航向环会继续把车按住，
        # 停得比发 0 速度那一刻准。
        self.declare_parameter('spin_scan_tol_deg', 1.5)
        # 提前量（度）：F407 的航向目标是"把 Wz 积分出来的"，它比实测 yaw 超前
        # 一个跟踪滞后 ω/heading_kp（当前调参 head_kp=2.4：45°/s 时约 19°）。
        # 等实测到 90° 再停，内部目标已经跑到 109°，车会继续转到 109°。
        # 所以提前这么多度就切到 /cmd_pose 的绝对角度目标，让车滑到 90° 停住。
        self.declare_parameter('spin_scan_stop_lead_deg', 15.0)
        # 圆环视觉矫正（calibrate 指令）最多等多久：要覆盖摄像头打开、识别
        # 稳定、小步对位的全部时间，给足余量。
        self.declare_parameter('calibrate_timeout_s', 60.0)
        # ---- 任务码动作原语的放置位姿（number_put/double_put）----
        # 三环独立查表：calibrate 对位后（车不动），分别实测"放环 1/2/3 成功"时的
        # 云台三轴角度填入 place_ringN_*。不做"基准+步进"的线性假设——旋转云台
        # 跨环的映射本身非线性，量三个填三个最准。double_put = 同环角度 + lift 抬高
        # stack_lift_deg（叠在第一批物料上方）。
        for _ring in (1, 2, 3):
            self.declare_parameter(f'place_ring{_ring}_yaw_deg', 0.0)
            self.declare_parameter(f'place_ring{_ring}_extend_deg',
                                   150.0 if _ring == 2 else 0.0)
            self.declare_parameter(f'place_ring{_ring}_lift_deg', 0.0)
        self.declare_parameter('stack_lift_deg', 0.0)         # 待标定：叠一层 lift 增量°
        self.declare_parameter('place_gripper_open_deg', 120.0)
        self.declare_parameter('place_settle_ms', 800)
        # ---- 载物盘三个料位角度（tray_slot 指令查表；实测填入 vehicle.yaml）----
        # place_tray 转 yaw 前先把 ext 收到这个角度（力臂最短、转动惯量最小）。
        # 放在机构完全收回的位置；序列里单条指令写 retract_deg 可覆盖。
        self.declare_parameter('place_tray_retract_extend_deg', 0.0)
        # yaw 还剩多久开始伸 ext（两条动作叠起来，差不多同时收工）。
        # 按秒而不是按度：50° 在 1180°/s 的 yaw 上只有 40ms，等于没提前。
        # 填 ext 从 retract 走到 extend_deg 大概要几秒即可（略小于它就行）。
        self.declare_parameter('place_tray_extend_lead_s', 0.6)
        # 兼容老写法：按角度提前多少度放行（和 lead_s 同时存在时任一满足即放行）。
        # 0 = 不用角度条件。
        self.declare_parameter('place_tray_extend_lead_deg', 0.0)
        self.declare_parameter('tray_slot1_deg', 0.0)
        self.declare_parameter('tray_slot2_deg', 60.0)
        self.declare_parameter('tray_slot3_deg', 120.0)
        # ---- color_pick / vision_pick 的抓取位姿 ----
        # 真值来自视觉程序 JSON（每个物料动态不同）；下面两组参数是"不动视觉
        # 程序"的调节手段：
        #   pick_default_* ：视觉 JSON 缺字段时的兜底值（默认全 0）；
        #   pick_*_offset  ：加在视觉输出上的整体修正（机械标定/系统偏差用，
        #                    比如实际总偏低 5° 就设 pick_lift_offset_deg=5）。
        self.declare_parameter('pick_default_yaw_deg', 0.0)
        self.declare_parameter('pick_default_lift_deg', 0.0)
        self.declare_parameter('pick_default_extend_deg', 0.0)
        self.declare_parameter('pick_safe_lift_deg', 0.0)
        self.declare_parameter('pick_gripper_open_deg', 120.0)
        self.declare_parameter('pick_gripper_close_deg', 35.0)
        self.declare_parameter('pick_settle_ms', 800)
        self.declare_parameter('pick_yaw_offset_deg', 0.0)
        self.declare_parameter('pick_lift_offset_deg', 0.0)
        self.declare_parameter('pick_extend_offset_deg', 0.0)

        self.arrive_tol_xy = float(self.get_parameter('arrive_tol_xy').value)
        self.arrive_tol_yaw = float(self.get_parameter('arrive_tol_yaw').value)
        self.arrive_timeout_s = float(self.get_parameter('arrive_timeout_s').value)
        self.turn_settle_s = float(self.get_parameter('turn_settle_s').value)
        self.turn_hold_s = float(self.get_parameter('turn_hold_s').value)
        self.gimbal_tol_deg = float(
            self.get_parameter('gimbal_arrive_tol_deg').value)
        self.gimbal_timeout_s = float(
            self.get_parameter('gimbal_arrive_timeout_s').value)
        self.gimbal_abs_timeout_s = float(
            self.get_parameter('gimbal_abs_arrive_timeout_s').value)
        self.gimbal_keepalive_s = float(
            self.get_parameter('gimbal_keepalive_s').value)
        self.gimbal_keepalive_tol_deg = float(
            self.get_parameter('gimbal_keepalive_tol_deg').value)
        sequence_file = str(self.get_parameter('sequence_file').value)
        self.default_script_timeout = float(self.get_parameter('script_timeout_s').value)
        self.calibrate_timeout_s = float(self.get_parameter('calibrate_timeout_s').value)
        self.spin_speed_dps = abs(float(
            self.get_parameter('spin_scan_speed_dps').value))
        self.spin_tol_deg = abs(float(
            self.get_parameter('spin_scan_tol_deg').value))
        self.spin_stop_lead_deg = abs(float(
            self.get_parameter('spin_scan_stop_lead_deg').value))
        # 旋转扫描的运行态（spin_scan 指令在 spinning 相位里用）
        self.spin_start_yaw = 0.0
        self.spin_target_yaw = 0.0   # 绝对目标航向（rad），结束时用 POSE 精确压住
        self.spin_last_yaw = 0.0
        self.spin_progress = 0.0
        self.spin_total = 0.0
        self.spin_rate = 0.0
        self.spin_sign = 1.0
        self.spin_lead_rad = 0.0     # 这一条 spin_scan 的提前收油量（rad）
        self.spin_stop_deadline = 0.0

        # ---- 发布的话题（本节点 -> 其他节点） ----
        self._pub_pose = self.create_publisher(Pose2D, '/cmd_pose', 10)                     # 位姿目标
        # init 指令：直接写里程计。f407_bridge 收下后把"当前位姿"定义成给定值
        # （和 calibrate 收官走的是同一条路，只是不需要视觉）。
        self._pub_set_odom = self.create_publisher(Pose2D, '/set_odom', 10)
        self._pub_servo = self.create_publisher(Float32MultiArray, '/cmd_servo', 10)        # 舵机 [夹爪,托盘,相机]
        self._pub_gimbal = self.create_publisher(Float32MultiArray, '/cmd_gimbal', 10)      # 云台 [yaw,lift,extend]
        self._pub_enable = self.create_publisher(Bool, '/cmd_enable', 10)                   # 使能
        self._pub_state = self.create_publisher(String, '/motion_state', 10)                # 进度状态(给上位机/屏幕看)
        # 控制权占用标志：True 期间手柄（joy_control）除失能键外全部让位。
        # 跑序列时按 10Hz 心跳重复发，手柄那边超时 0.6s 没收到就自动恢复手动，
        # 避免本节点崩溃后把手柄永久锁死。
        self._pub_active = self.create_publisher(Bool, '/motion_active', 10)

        # ---- 旋转扫描（spin_scan 指令）----
        # 为什么不用 /cmd_pose 转：位置环会把车"甩"到目标朝向（PID 全速），
        # 转得快、点云拖成扇形，扫出来的图没法用。用 /cmd_vel 给恒定角速度，
        # F407 那边照样把它积分进航向目标，停手后航向环还会按住不动。
        self._pub_vel = self.create_publisher(Twist, '/cmd_vel', 10)
        # 通知上位机"开始/结束攒点云"（上位机是唯一读雷达的进程）。
        # 载荷就是 "start" / "done"；上位机没开也不影响动作本身。
        self._pub_spin = self.create_publisher(String, '/spin_scan', 10)

        # ---- 订阅的话题（其他节点 -> 本节点） ----
        self.create_subscription(Odometry, '/odom', self._cb_odom, 10)          # 里程计：判断到位
        self.create_subscription(String, '/motion_load', self._cb_load, 10)     # 上位机下发序列
        self.create_subscription(Bool, '/motion_stop', self._cb_stop, 10)       # 上位机叫停
        # 统一视觉节点：calibrate / color_pick / vision_put 都走这条命令通道
        self._pub_vision_cmd = self.create_publisher(String, '/vision/command', 10)
        self.create_subscription(String, '/vision/result', self._cb_vision_result, 10)
        self.create_subscription(String, '/vision/status', self._cb_vision_status, 10)
        # 任务码（qr_scanner 节点）：指令里的 $b1c1$ 等占位符在执行时用它的值替换
        self.create_subscription(String, '/task_code_decoded',
                                 self._cb_task_code, 10)
        # 云台实测角：[yaw, lift, extend]。gimbal_yaw/lift/ext 相对指令要靠它起算，
        # 因为 color_pick 期间是视觉子程序自己在动云台，状态机并不知道最终停在哪。
        self.create_subscription(Float32MultiArray, '/gimbal_state',
                                 self._cb_gimbal_state, 10)
        # 手柄/视觉的速度指令：一旦真有人手动驱动云台，立刻放弃位置续命，
        # 否则位置模式会在保持期内把手柄速度顶掉。
        self.create_subscription(Float32MultiArray, '/cmd_gimbal_vel',
                                 self._cb_gimbal_vel_override, 10)

        # ---- 内部状态 ----
        self.odom = None            # 最新里程计 (x, y, theta)，单位 米/米/弧度
        self.commands = []          # 指令序列（list of dict）
        self.index = -1             # 当前执行到第几条（-1 = 还没开始）
        # 状态机状态：
        #   idle 空闲 / stepping 连续执行 / moving 平移中 / settling 到点停稳
        #   turning 原地转向 / waiting 等延时 / proc 等子程序 / fixing 等圆环视觉矫正
        self.phase = 'idle'
        self.deadline = 0.0         # delay 指令的到期时间
        self.move_deadline = 0.0    # 当前阶段（走/停稳/转）的超时时间

        # 圆环视觉矫正（calibrate 指令）等待状态
        self._fix_result = None     # vision_node calibrate 业务回传的 JSON
        self._fix_deadline = 0.0    # 矫正超时时刻

        # 里程计初始化（init 指令）等待状态
        self._init_target = (0.0, 0.0, None)   # (x m, y m, yaw rad/None=保持)
        self._init_deadline = 0.0              # 等 /odom 变成目标值的超时时刻
        self._init_last_pub = 0.0              # 上次重发 /set_odom 的时刻
        self._init_tol_xy = 0.005              # 确认生效的容差：5mm
        self._init_tol_yaw = 0.02              # 约 1.1°

        # 任务码占位符表：{'b1c1': 4, 'b1p1': 3, ...}，来自 /task_code_decoded
        self._task_params = {}

        # 绝对位姿目标（世界系）：从"当前里程计"出发，逐条指令累计
        self.tx = 0.0
        self.ty = 0.0
        self.tyaw = 0.0
        # 行进段锁定的车头朝向：出发那一刻的里程计 yaw。平移期间 POSE 帧的
        # theta 一直发它，F407 航向环把车头锁住，车只平移不转。
        self.move_yaw = 0.0
        # 转向到位后开始计时的时刻；必须连续稳定 turn_hold_s 才放行。
        self.yaw_stable_since = 0.0
        # 到达当前目标时是否必须等车头也转到位。goto 可以带 arrive_yaw=False：
        # 中间航点只走平移段，不转向、也不等朝向；最后一个航点才原地转。
        self.wait_yaw = True

        # 舵机角度镜像（F407 上电默认：夹爪90 托盘0 相机90），供 plate/cam 单独设值时补齐整组
        # [夹爪, 载物盘, 相机] 镜像。初值必须和 F407 上电角一致
        # （RobotConfig.h：SERVO_GRIPPER_INIT=100 / SERVO_PLATE_INIT=180 / CAM=90），
        # 否则第一条只改一个舵机的指令会把另外两个拽回旧值。
        self.servo = [100.0, 180.0, 90.0]

        # 云台角度镜像 [yaw, lift, extend]
        #   gimbal_actual：/gimbal_state 回传的实测角
        #   gimbal_target：状态机这边认为"已经命令到位"的角度，供相对指令累加。
        #                   None = 还没同步，下一条相对指令用实测角起算。
        # 为什么要 target 而不是直接用 actual：`gimbal_lift -20` 连写两条时，
        # 第一条还没物理到位就跑第二条，用 actual 会两条都算成 -20（只降一次）。
        self.gimbal_actual = [0.0, 0.0, 0.0]
        self.gimbal_target = None
        # 单轴相对微调的"等到位"状态（phase == 'gimbal' 时有效）
        #   轴号 0=yaw 1=lift 2=extend；_gimbal_wait_deg 是该轴的目标角
        self._gimbal_wait_axis = -1
        self._gimbal_wait_deg = 0.0
        self._gimbal_wait_tol = 2.0
        # 绝对 gimbal 指令等到位：True 时等三轴全部进容差（_gimbal_wait_targets）
        self._gimbal_wait_all = False
        self._gimbal_wait_targets = [0.0, 0.0, 0.0]
        # True = 这次不是"等它到位"，而是提前放行。
        # 只有 place_tray 的第一段用：yaw 快到位时提前开始伸 ext，两者同时收工。
        #   放行条件 = 另两轴已到位 且（yaw 进 lead 度内 或 yaw 剩余时间 ≤ lead_s）
        self._gimbal_wait_lead = False
        self._gimbal_wait_lead_s = None     # 秒；None = 不按时间放行
        # 三轴实测转速（°/s，EMA）。yaw 那个用来把"剩余角度"换成"剩余时间"
        # ——光按角度算提前量，yaw 跑到 1180°/s 时 50° 只有 40ms，等于没提前；
        # 另两轴用来判断"是不是已经停了"（目标不可达时 F407 会把速度压 0）。
        self._gimbal_rates = [0.0, 0.0, 0.0]
        self._gimbal_rate_prev = None
        self._gimbal_rate_t = 0.0
        self._gimbal_wait_t0 = 0.0         # 当前这条 gimbal 指令下发时刻
        self.gimbal_deadline = 0.0
        # 上一次重发 /cmd_gimbal 续命的时间（F407 位置目标只保持 3s，见 _tick）
        self._gimbal_repub_t = 0.0
        # 续命截止时刻：0 = 当前没有需要续命的目标。下发云台目标时重新计时，
        # 到位或超时后归零（序列结束进入 idle 后仍会继续，直到云台真的到位）。
        self._gimbal_keepalive_deadline = 0.0

        # ---- 动作序列里启动的子程序（script / align / vision_pick）----
        self._proc = None              # subprocess.Popen
        self._proc_lines = queue.Queue()   # 后台线程把 stdout 行丢进来
        self._proc_kind = ''           # script / align / vision_pick
        self._proc_cmd = {}            # 当前子程序对应的指令字典
        self._proc_deadline = 0.0      # 超时时刻
        self._proc_result = None       # 从 stdout / result_file 解析出的 JSON
        self._proc_thread = None       # stdout 读取线程

        # ---- 统一视觉节点（vision_node）----
        # 摄像头由 vision_node 常驻持有；这里只发业务命令、收结果。
        self._vision_node_in = queue.Queue()   # /vision/result 解析后的消息
        self._vision_node_ok = False           # 收到过 /vision/status
        self._vision_node_t = 0.0
        self._vision_expected = ''             # 当前等待的 action（过滤迟到的旧结果）
        self._vision_label = 'color_pick'      # 结果交给 _apply_vision_result 时用的标签
        self._vision_deadline = 0.0            # 当前这次业务的等待截止
        self._vision_color = None              # 正在等的颜色（只用于提示）
        self._vision_debug = False             # 当前是 track_debug（纯调参）
        # 每条指令的动作探针（见 _probe_start/_probe_sample/_probe_finish）：
        # 记录该指令耗时、各轴行程和"反向次数"，用于排查某轴来回震荡。
        self._probe = None

        # 若有启动参数指定的序列文件，先加载（不自动开始，等上位机下发 start）
        if sequence_file:
            self._load_file(sequence_file)

        # 执行器推进频率。/gimbal_state 和 F407 回传同频（50Hz），tick 也设 50Hz：
        # "到位 → 下一条"的延迟从 20Hz 时的 ±50ms 降到 ±20ms。
        tick_hz = max(1.0, float(self.get_parameter('tick_hz').value))
        self._timer = self.create_timer(1.0 / tick_hz, self._tick)
        self.get_logger().info(
            f'状态机就绪（tick {tick_hz:.0f}Hz），等待 /motion_load 下发指令序列')

    # ---------------- 订阅回调 ----------------

    def _cb_odom(self, msg: Odometry):
        """里程计：只记录 x、y 和朝向角 theta（从四元数里反解出来）。"""
        q = msg.pose.pose.orientation
        # 绕 Z 轴的偏航角 = atan2(2*(w*z + x*y), 1 - 2*(y^2 + z^2))
        theta = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                           1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.odom = (msg.pose.pose.position.x, msg.pose.pose.position.y, theta)

    def _cb_gimbal_vel_override(self, msg: Float32MultiArray):
        """收到非零云台速度指令 → 放弃位置目标续命（有人要手动接管云台）。

        joy_control 空闲时也会周期性发 [0,0,0]，所以只认真正非零的速度。
        """
        if any(abs(float(v)) > 1.0 for v in msg.data[:3]):
            self._gimbal_keepalive_deadline = 0.0

    def _cb_gimbal_state(self, msg: Float32MultiArray):
        """云台实测角 [yaw, lift, extend]（F407 每帧回传）。

        第一次收到（或刚被重置）时顺手把"目标镜像"对齐到实测值，
        这样相对指令永远是从云台现在的位置起算。
        """
        if len(msg.data) < 3:
            return
        self.gimbal_actual = [float(msg.data[0]), float(msg.data[1]),
                              float(msg.data[2])]
        if self.gimbal_target is None:
            self.gimbal_target = list(self.gimbal_actual)

    def _gimbal_target(self):
        """取相对指令的累加基准；没有实测值时退回全 0。"""
        if self.gimbal_target is None:
            self.gimbal_target = list(self.gimbal_actual)
        return self.gimbal_target

    def _cb_load(self, msg: String):
        """上位机下发序列：解析 JSON，立刻从"当前所在位置"开始执行。"""
        self._load_json(msg.data)

    def _cb_stop(self, msg: Bool):
        """上位机叫停 / 手柄 B 键强制停：停在原地（把当前位置设为目标=锁定），状态机回到 idle。

        已经停了就直接返回：手柄 B 键和上位机 stop 可能连着来，
        重复处理会多发一次 POSE。
        """
        if bool(msg.data) and self.phase != 'idle':
            # 正在旋转扫描时被叫停：先补一帧 0 速度 + 通知上位机收工，
            # 否则上位机会一直以为"还在扫"，地图永远不冻结。
            if self.phase == 'spinning':
                self._publish_vel(0.0)
                self._pub_spin.publish(String(data='done'))
            self._kill_proc()                            # 停止时把视觉/脚本子进程也收掉
            self._vision_stop()                          # 常驻视觉进程（摄像头）一并释放
            self._fix_result = None                      # 挂起的圆环矫正结果一并作废
            self._probe_finish()                         # 被叫停也结算一下当前指令
            self.phase = 'idle'
            self.index = -1
            self._pub_active.publish(Bool(data=False))   # 交还控制权给手柄
            self._publish_state('已停止')
            # 把当前位置设为目标位姿发给 F407，让它"锁"在原地不动
            if self.odom is not None:
                self._publish_pose(self.odom[0], self.odom[1], self.odom[2])

    def _cb_vision_result(self, msg: String):
        """统一视觉节点 /vision/result。

        calibrate 的结果走原来的 _fix_result/fixing 流程；color_pick / vision_put
        走 'vision' 流程。_vision_expected 用来丢掉上一条动作迟到的结果。
        """
        try:
            data = json.loads(msg.data)
        except Exception:  # noqa: BLE001
            return
        if not isinstance(data, dict):
            return
        action = str(data.get('action') or '')
        if self._vision_expected and action and action != self._vision_expected:
            return
        if action == 'calibrate':
            self._fix_result = data
            return
        self._vision_node_in.put(data)

    def _cb_vision_status(self, msg: String):
        self._vision_node_ok = True
        self._vision_node_t = self._now()

    def _cb_task_code(self, msg: String):
        """qr_scanner 的任务码：展开成 {b1c1: 颜色, b1p1: 位置, ...} 平铺表。"""
        try:
            data = json.loads(msg.data)
        except Exception:  # noqa: BLE001
            return
        if not isinstance(data, dict):
            return
        flat = {}
        for i, v in enumerate(data.get('batch1_colors') or []):
            flat[f'b1c{i + 1}'] = v
        for i, v in enumerate(data.get('batch1_places') or []):
            flat[f'b1p{i + 1}'] = v
        for i, v in enumerate(data.get('batch2_colors') or []):
            flat[f'b2c{i + 1}'] = v
        for i, v in enumerate(data.get('batch2_places') or []):
            flat[f'b2p{i + 1}'] = v
        if flat and flat != self._task_params:
            self.get_logger().info(f'任务码就绪，占位符可用：{flat}')
        self._task_params = flat

    def _resolve_token(self, value, what: str):
        """把 '$b1c1$' 占位符换成任务码数值；普通值原样返回。缺任务码抛 KeyError。"""
        if isinstance(value, str):
            m = re.fullmatch(r'\s*\$\s*(\w+)\s*\$\s*', value)
            if m:
                key = m.group(1)
                if key in self._task_params:
                    return self._task_params[key]
                raise KeyError(f'${key}$（任务码还没扫到？）')
        return value

    def _ring_place_cmd(self, number: int, layer: int) -> dict:
        """由环号(1~3)和层(0/1)查表得到 place 宏参数（三环角度独立标定，见
        vehicle.yaml 注释；车必须已 calibrate 对位且不动）。层 1 = 同环角度 +
        lift 抬高 stack_lift_deg（叠在第一批物料上方）。"""
        gp = self.get_parameter
        n = int(number)
        return {
            'cmd': 'place',
            'yaw_deg': float(gp(f'place_ring{n}_yaw_deg').value),
            'lift_deg': float(gp(f'place_ring{n}_lift_deg').value)
                         + layer * float(gp('stack_lift_deg').value),
            'extend_deg': float(gp(f'place_ring{n}_extend_deg').value),
            'gripper_open': float(gp('place_gripper_open_deg').value),
            'gripper_close': 35.0,
            'settle_ms': int(gp('place_settle_ms').value),
        }

    @staticmethod
    def _pose_store_path() -> str:
        return (os.environ.get('VISION_PUT_POSES')
                or os.path.expanduser('~/.ros/vision_put_poses.json'))

    @staticmethod
    def _input_pose_key(yaw: float, lift: float, extend: float) -> str:
        """和 vision_put_align._derive_pose_key 用同一套规则，保证能对上记录。"""
        return 'input:%d,%d,%d' % (int(round(yaw)), int(round(lift)),
                                   int(round(extend)))

    def _load_learned_pose(self, key: str):
        """读 vision_put 记录的最终位姿；没有/损坏/非有限数返回 None。"""
        if not key:
            return None
        try:
            with open(self._pose_store_path(), 'r', encoding='utf-8') as f:
                doc = json.load(f)
            entry = (doc.get('poses') or {}).get(key)
            pose = [float(entry['yaw_deg']), float(entry['lift_deg']),
                    float(entry['extend_deg'])]
        except (OSError, ValueError, KeyError, TypeError, AttributeError):
            return None
        return pose if all(math.isfinite(v) for v in pose) else None

    def _load_last_pose(self):
        """取 vision_put 最后写入的那条位姿，返回 (pose, key)；没有返回 (None, '')。"""
        try:
            with open(self._pose_store_path(), 'r', encoding='utf-8') as f:
                doc = json.load(f)
            key = str(doc.get('last') or '')
            entry = (doc.get('poses') or {}).get(key)
            pose = [float(entry['yaw_deg']), float(entry['lift_deg']),
                    float(entry['extend_deg'])]
        except (OSError, ValueError, KeyError, TypeError, AttributeError):
            return None, ''
        if not all(math.isfinite(v) for v in pose):
            return None, ''
        return pose, key

    def _explicit_place_cmd(self, cmd: dict, layer: int) -> dict:
        """double_put 的显式三轴模式（暂存区/任意位姿放置）。

        输入（共 7 个，number 可省略）：
            yaw_deg / lift_deg / extend_deg   盲放三轴基准
            use_last                          1=优先用 vision_put 该工位的最终位姿
            offset_yaw_deg / offset_lift_deg / offset_extend_deg
                                              目标 = 基准 - 偏移
        缺的轴如果有 number，就退回环号表；没有就按 0。
        显式三轴模式**不再自动加 stack_lift_deg**：叠层高度直接写进 lift_deg。
        """
        gp = self.get_parameter
        axes = ('yaw_deg', 'lift_deg', 'extend_deg')
        base = []
        for axis in axes:
            raw = cmd.get(axis)
            if raw is None or raw == '':
                base.append(None)
            else:
                base.append(float(self._resolve_token(raw, axis)))

        # 缺轴兜底：有环号就查环号表（保留旧的按环号行为），否则 0
        if any(value is None for value in base) and cmd.get('number') not in (None, ''):
            try:
                number = int(self._resolve_token(cmd.get('number'), 'number'))
                table = self._ring_place_cmd(number, layer)
                for i, axis in enumerate(axes):
                    if base[i] is None:
                        base[i] = float(table[axis])
            except (KeyError, TypeError, ValueError):
                pass
        base = [0.0 if value is None else value for value in base]

        # 学习位姿：key 用**输入基准**算，和 vision_put 记录时一致；
        # 也允许显式 pose_key（例如同一工位输入值微调后仍指向同一条记录）。
        try:
            use_last = int(float(self._resolve_token(
                cmd.get('use_last', 0), 'use_last')))
        except (KeyError, TypeError, ValueError):
            use_last = 0
        key = str(cmd.get('pose_key') or '').strip() or \
            self._input_pose_key(*base)
        used_key = key
        learned = self._load_learned_pose(key) if use_last else None
        if use_last and learned is None and not str(cmd.get('pose_key') or '').strip():
            # 输入值换了/没有对应记录时，退回 vision_put **最后一次**写入的位姿。
            # 显式写了 pose_key 就不退回，避免拿错工位。
            learned, last_key = self._load_last_pose()
            if learned is not None:
                used_key = last_key
                self.get_logger().warning(
                    f'double_put 没找到 key={key} 的学习位姿，'
                    f'退回全局上一次闭环 key={last_key}')
        source = '学习位姿' if learned is not None else '输入位姿'
        if learned is not None:
            base = list(learned)

        # 偏移：目标 = 基准 - offset（负 offset 等于往正方向补）
        offsets = []
        for axis in ('offset_yaw_deg', 'offset_lift_deg',
                     'offset_extend_deg'):
            try:
                offsets.append(float(cmd.get(axis, 0.0) or 0.0))
            except (TypeError, ValueError):
                offsets.append(0.0)
        target = [base[i] - offsets[i] for i in range(3)]

        self.get_logger().info(
            f'double_put {source} key={used_key}：'
            f'yaw {base[0]:+.1f}→{target[0]:+.1f} '
            f'lift {base[1]:+.1f}→{target[1]:+.1f} '
            f'ext {base[2]:+.1f}→{target[2]:+.1f}（减偏移）')
        return {
            'cmd': 'place',
            'yaw_deg': target[0],
            'lift_deg': target[1],
            'extend_deg': target[2],
            'gripper_open': float(gp('place_gripper_open_deg').value),
            'gripper_close': 35.0,
            'settle_ms': int(gp('place_settle_ms').value),
        }

    # ---------------- 序列加载 ----------------

    def _load_file(self, path: str):
        """从文件读指令序列（启动参数指定时用）。"""
        try:
            with open(path, 'r', encoding='utf-8') as f:
                self._load_json(f.read())
        except Exception as e:
            self.get_logger().error(f'读序列文件失败 {path}: {e}')

    def _load_json(self, text: str):
        """解析一段 JSON 文本为指令序列，并立刻开始执行。"""
        try:
            data = json.loads(text)
        except Exception as e:
            self._publish_state(f'JSON 解析失败: {e}')
            self.get_logger().error(f'JSON 解析失败: {e}')
            return
        # 支持两种写法：直接是命令数组，或 {"commands": [...]}
        self.commands = data['commands'] if isinstance(data, dict) else data
        if not isinstance(self.commands, list):
            self._publish_state('序列格式错误：应为命令数组')
            return
        # 抓取/放置宏展开成基本指令，状态机本体不用认识宏
        self.commands = self._expand_macros(self.commands)
        # 新序列从"云台现在实际在哪"开始累加相对指令：两次运行之间可能用手柄
        # 调过云台，不重新对齐的话第一条 gimbal_lift 会跳回上次的旧位置。
        self.gimbal_target = None
        self._gimbal_keepalive_deadline = 0.0
        self._publish_state(f'已加载 {len(self.commands)} 条指令，等待开始')
        self.get_logger().info(f'加载序列：{len(self.commands)} 条')
        self._start()

    def _start(self):
        """开始执行：把绝对目标位姿初始化为"当前里程计位置"，从第 0 条开始。"""
        if self.odom is None:
            self._publish_state('还没收到里程计(F407 未回传)，无法开始，请检查串口')
            self.get_logger().error('无里程计，无法开始')
            return
        self._kill_proc()                           # 上一条序列残留的脚本先收掉
        # 上一条序列留下的常驻视觉进程也收掉：它可能在跟一个已经没人要的颜色，
        # 结果行还压在 stdout 队列里，会让新序列的第一条 color_pick 读到旧结果。
        self._vision_stop()
        self._vision_debug = False
        self._fix_result = None                     # 挂起的圆环矫正结果一并作废
        self.tx, self.ty, self.tyaw = self.odom   # 从当前真实位置出发
        self.yaw_stable_since = 0.0
        self._probe = None                          # 上一条序列的探针作废
        self.index = -1
        self.phase = 'stepping'                     # 进入执行循环
        self._pub_active.publish(Bool(data=True))   # 立刻占控制权，别等到第一个 _tick
        self._publish_state('开始执行')

    # ---------------- 状态机主循环 ----------------

    def _gimbal_arrived(self) -> bool:
        """三轴实测角是否都进入续命容差（/gimbal_state 50Hz）。"""
        if self.gimbal_target is None:
            return True
        return all(abs(float(a) - float(t)) <= self.gimbal_keepalive_tol_deg
                   for a, t in zip(self.gimbal_actual, self.gimbal_target))

    def _gimbal_keepalive(self):
        """按 0.5s 重发当前 /cmd_gimbal 目标，给 F407 的 3s 位置保持续命。

        必须独立于 phase：序列里的 `gimbal` 是"发了就走"，最后一条 gimbal
        很可能在云台还没走完时序列就 _finish() 进入 idle。如果 idle 就不再
        重发，F407 的 3s 保持到期后会退回速度模式把云台停下——表现就是
        "gimbal 指令走一半停下"。这里一直续命到三轴都进容差，或到安全上限。

        color_pick 等子程序（proc/fixing）是用 /cmd_gimbal_vel 自己驱动云台的，
        必须跳过，否则位置模式会抢走速度模式。
        """
        if self.phase in ('proc', 'fixing', 'vision') or self.gimbal_target is None:
            return
        if self._gimbal_keepalive_deadline <= 0.0:
            return
        now = self._now()
        if self._gimbal_arrived():
            self._gimbal_keepalive_deadline = 0.0
            return
        if now >= self._gimbal_keepalive_deadline:
            self._gimbal_keepalive_deadline = 0.0
            self.get_logger().warning(
                f'云台续命 {self.gimbal_keepalive_s:.0f}s 仍未到位，停止重发')
            return
        if now - self._gimbal_repub_t >= 0.5:
            self._gimbal_repub_t = now
            self._pub_gimbal.publish(
                Float32MultiArray(data=list(self.gimbal_target)))

    # ---------------- 每条指令的动作探针（排查"某轴来回震荡"） ----------------

    def _update_gimbal_rate(self):
        """用 /gimbal_state 采样估三轴转速（EMA，约 60ms 时间常数）。

        "yaw 还要多久转完" = 剩余角度 ÷ 这个转速，place_tray 的提前放行靠它。
        """
        now = self._now()
        prev = self._gimbal_rate_prev
        if prev is not None:
            dt = now - self._gimbal_rate_t
            if dt > 1e-4:
                for i in range(3):
                    inst = (self.gimbal_actual[i] - prev[i]) / dt
                    self._gimbal_rates[i] = (0.35 * inst
                                             + 0.65 * self._gimbal_rates[i])
        self._gimbal_rate_prev = list(self.gimbal_actual)
        self._gimbal_rate_t = now

    def _probe_start(self, cmd: dict):
        """一条指令开始：先结算上一条，再重新开一张记录。"""
        self._probe_finish()
        # 每条指令重新估转速：上一条的旧速度不能拿来算这一条还要转多久
        self._gimbal_rates = [0.0, 0.0, 0.0]
        self._gimbal_rate_prev = None
        self._probe = {
            'index': self.index,
            'name': str(cmd.get('cmd', '?')),
            't0': self._now(),
            'start': list(self.gimbal_actual),
            'end': list(self.gimbal_actual),
            'last': list(self.gimbal_actual),
            'pivot': list(self.gimbal_actual),
            'dir': [0, 0, 0],
            'rev': [0, 0, 0],
            'lo': list(self.gimbal_actual),
            'hi': list(self.gimbal_actual),
        }

    def _probe_sample(self):
        """每拍采一次三轴实测角：记行程范围 + 数"反向"（超过 2° 的方向翻转）。"""
        p = self._probe
        if p is None:
            return
        for i in range(3):
            a = float(self.gimbal_actual[i])
            p['end'][i] = a
            if a < p['lo'][i]:
                p['lo'][i] = a
            if a > p['hi'][i]:
                p['hi'][i] = a
            d = a - p['last'][i]
            if abs(d) >= 0.3:                 # 0.3° 以下当噪声，不算方向
                sign = 1 if d > 0 else -1
                if p['dir'][i] == 0:
                    p['dir'][i] = sign
                elif sign != p['dir'][i]:
                    if abs(a - p['pivot'][i]) >= 2.0:
                        p['rev'][i] += 1      # 真掉头（走够 2° 才认）
                        p['pivot'][i] = a
                        p['dir'][i] = sign
                else:
                    p['pivot'][i] = a
            p['last'][i] = a

    def _probe_finish(self):
        """一条指令结束：把耗时和"哪个轴动了、动了多远、掉了几次头"打出来。

        反向次数是找震荡用的：正常一条 gimbal 指令每轴最多 1 次反
        （过冲回一点）；出现 3 次以上就说明有东西在抢这一轴——
        典型是视觉速度环和位置目标互相打架，或者两段目标接得太近。
        """
        p = self._probe
        self._probe = None
        if p is None:
            return
        took = self._now() - p['t0']
        parts = []
        for i, name in enumerate(('yaw', 'lift', 'extend')):
            span = max(abs(p['end'][i] - p['start'][i]), p['hi'][i] - p['lo'][i])
            if span < 1.0 and p['rev'][i] == 0:
                continue
            parts.append(f'{name} {p["start"][i]:+.0f}→{p["end"][i]:+.0f}'
                         f'[{p["lo"][i]:+.0f},{p["hi"][i]:+.0f}]'
                         f'{"" if p["rev"][i] == 0 else f" 反向{p["rev"][i]}次"}')
        if took >= 0.05 and parts:
            self.get_logger().info(
                f'[{p["index"] + 1}/{len(self.commands)}] {p["name"]} '
                f'用时 {took:.2f}s：' + '，'.join(parts))

    def _tick(self):
        """按 tick_hz 推进状态机（默认 50Hz = 20ms 一拍）。"""
        self._probe_sample()
        self._update_gimbal_rate()
        if self.phase != 'idle':
            self._pub_active.publish(Bool(data=True))   # 占用控制权心跳（手柄靠它判断要不要让位）

        # ---- 云台目标保活（idle 时也要跑，见 _gimbal_keepalive）----
        self._gimbal_keepalive()

        if self.phase == 'idle':
            return
        if self.phase == 'proc':
            # 等子程序跑完。完成时 _poll_proc 会把 phase 改成 stepping（继续）
            # 或 moving（视觉校准后重新下发目标，等车到位）。
            if not self._poll_proc():
                return
            if self.phase != 'stepping':
                return
        if self.phase == 'fixing':
            # 等 vision_node 完成圆环对位 + 里程计重置
            if self._fix_result is None:
                if self._now() > self._fix_deadline:
                    self._vision_stop()      # 超时：取消这轮 calibrate 业务
                    self._publish_state(
                        f'[{self.index+1}/{len(self.commands)}] 视觉矫正超时'
                        f'（{self.calibrate_timeout_s:.0f}s），跳过（里程计未重置）')
                    self.phase = 'stepping'
                return
            result = self._fix_result
            self._fix_result = None
            if result.get('ok'):
                # 里程计已被 vision_node 重置；目标位姿同步到矫正后的真实位姿，
                # 后续指令自动活在修正坐标系里（f407_bridge 负责双向换算）。
                self.tx = float(result.get('x_m', self.tx))
                self.ty = float(result.get('y_m', self.ty))
                self.tyaw = float(result.get('yaw_rad', self.tyaw))
                self._publish_state(
                    f'[{self.index+1}/{len(self.commands)}] 视觉矫正完成：'
                    f'里程计已重置到 ({self.tx:+.3f},{self.ty:+.3f})m '
                    f'{math.degrees(self.tyaw):+.1f}°')
            else:
                self._publish_state(
                    f'[{self.index+1}/{len(self.commands)}] 视觉矫正失败：'
                    f'{result.get("reason", "未知原因")}，跳过（里程计未重置）')
            self.phase = 'stepping'
            return
        if self.phase == 'odom_init':
            # init：把当前位姿定义成给定 odom 值。f407_bridge 收 /set_odom 后
            # 改偏移，/odom 下一帧就会变成目标值；这里等它真的变了再放行，
            # 避免"桥接节点还没收到 F407 原始里程计、丢弃了这条"时继续按错误
            # 位姿执行后续相对动作。
            tx, ty, tyaw = self._init_target
            odom = self.odom
            if odom is None:
                if self._now() > self._init_deadline:
                    self._publish_state(
                        f'[{self.index+1}/{len(self.commands)}] init 超时：'
                        '还没收到 /odom，里程计未重置')
                    self.phase = 'stepping'
                return
            if tyaw is None:
                tyaw = odom[2]          # 不写 yaw = 保持当前航向
            if (abs(odom[0] - tx) <= self._init_tol_xy
                    and abs(odom[1] - ty) <= self._init_tol_xy
                    and abs(self._angle_diff(odom[2], tyaw))
                    <= self._init_tol_yaw):
                self.tx, self.ty, self.tyaw = odom[0], odom[1], odom[2]
                self._publish_state(
                    f'[{self.index+1}/{len(self.commands)}] 里程计已初始化：'
                    f'({odom[0]:+.3f},{odom[1]:+.3f})m '
                    f'{math.degrees(odom[2]):+.1f}°')
                self.phase = 'stepping'
                return
            if self._now() > self._init_deadline:
                # 超时：不改内部目标（否则后续相对动作会按目标而不是实际算），
                # 一律以实际里程计为准。
                self.tx, self.ty, self.tyaw = odom[0], odom[1], odom[2]
                self._publish_state(
                    f'[{self.index+1}/{len(self.commands)}] init 超时：'
                    f'/odom 仍是 ({odom[0]:+.3f},{odom[1]:+.3f})m '
                    f'{math.degrees(odom[2]):+.1f}°，按实际位姿继续')
                self.phase = 'stepping'
                return
            # 每 100ms 重发一次：桥接节点收到首帧原始里程计后才会接受 /set_odom
            if self._now() - self._init_last_pub >= 0.1:
                self._init_last_pub = self._now()
                self._publish_set_odom(tx, ty, tyaw)
            return
        if self.phase == 'moving':
            if not self._arrived_xy():   # 位置还没到，继续平移
                if self.move_deadline and self._now() > self.move_deadline:
                    self._abort_timeout()   # 超时：锁定当前位置，交还控制权
                    return
                # 周期重发目标位姿：F407 收到任何 VEL 帧都会清掉 PosTarget.Valid，
                # 重发能保证偶发的速度帧（比如 B 键失能那一帧）不会让闭环中断。
                # 注意 theta 发 move_yaw（出发朝向），行进段不转车头。
                self._publish_pose(self.tx, self.ty, self.move_yaw)
                return
            # 位置到点了。不需要转 / 朝向已经够准 → 直接下一条；
            # 否则先停稳，再原地转向。
            if not self.wait_yaw or self._arrived_yaw():
                self.phase = 'stepping'
            else:
                self._publish_pose(self.tx, self.ty, self.move_yaw)
                self.phase = 'settling'
                self.move_deadline = self._now() + max(0.0, self.turn_settle_s)
                self._publish_state(
                    f'位置到位，停稳 {max(0.0, self.turn_settle_s):.1f}s 后原地转向 '
                    f'{math.degrees(self.tyaw):+.0f}°')
                return
        elif self.phase == 'settling':
            if self._now() < self.move_deadline:   # 还在停稳
                self._publish_pose(self.tx, self.ty, self.move_yaw)
                return
            # 停稳结束：下发最终朝向，车原地转。
            self._publish_pose(self.tx, self.ty, self.tyaw)
            self.phase = 'turning'
            self.move_deadline = self._now() + self.arrive_timeout_s
            self.yaw_stable_since = 0.0
            self._publish_state(f'原地转向 {math.degrees(self.tyaw):+.0f}°')
            return
        elif self.phase == 'turning':
            if self._arrived_yaw():
                # 进入容差只是"可能到了"：F407 可能还带着角速度，odom 噪声
                # 也可能恰好扫过容差。必须连续 turn_hold_s 都在容差内才放行，
                # 否则下一段平移会和残余转动叠在一起（看起来就是没转到位就开走）。
                if self.yaw_stable_since <= 0.0:
                    self.yaw_stable_since = self._now()
                if self._now() - self.yaw_stable_since >= max(0.0, self.turn_hold_s):
                    self.yaw_stable_since = 0.0
                    self.phase = 'stepping'
                else:
                    self._publish_pose(self.tx, self.ty, self.tyaw)
                    return
            else:
                self.yaw_stable_since = 0.0   # 又转出容差了，重新计时
                if self.move_deadline and self._now() > self.move_deadline:
                    self._abort_timeout()
                    return
                self._publish_pose(self.tx, self.ty, self.tyaw)
                return
        elif self.phase == 'spinning':
            # 恒速旋转，按"累计转过多少度"判结束（不是按目标朝向的误差）。
            # 用累计量是因为 F407 那边是"Wz 积分成航向目标"，中途丢了帧也只会
            # 慢一点，不会突然反向追一个越跑越远的目标。
            if self.odom is None:
                self._spin_finish('里程计丢了')
                return
            d = self._angle_diff(self.odom[2], self.spin_last_yaw)
            self.spin_last_yaw = self.odom[2]
            self.spin_progress += d
            remain = self.spin_total - self.spin_progress
            tol = math.radians(self.spin_tol_deg)
            # 提前 spin_lead_rad 就收油。F407 的航向目标是把收到的 Wz 积分出来的，
            # 它比实测 yaw 超前一个跟踪滞后 ω/head_kp；等实测到 90° 再停，内部
            # 目标已经跑到 90°+滞后，车会继续转过去 —— 这就是"设 90 实际转了
            # 100 多度"的原因，而且转得越快滞后越大。
            arrived = ((self.spin_total >= 0.0
                        and remain <= tol + self.spin_lead_rad) or
                       (self.spin_total < 0.0
                        and remain >= -(tol + self.spin_lead_rad)))
            if arrived:
                # 顺序不能反：VEL 帧会清掉 F407 的 PosTarget.Valid。
                # 先发一帧 0 清掉残留 Wz（否则内部目标还会继续积分），
                # 再用 POSE 把航向目标钉死在精确角度上 —— 之后完全由 F407
                # 的航向环收敛，不依赖"积分出来的目标"。
                self._publish_vel(0.0)
                if self.odom is not None:
                    self._publish_pose(self.odom[0], self.odom[1],
                                       self.spin_target_yaw)
                self.spin_stop_deadline = self._now() + 2.0
                self.phase = 'spin_stop'
                return
            if self.move_deadline and self._now() > self.move_deadline:
                self._spin_finish('超时')
                return
            self._publish_vel(self.spin_sign * self.spin_rate)
            return
        elif self.phase == 'spin_stop':
            # 等 F407 收敛到 POSE 的精确航向。这里**不能再发 VEL**：
            # VEL 帧会清掉 PosTarget.Valid，刚发下去的 POSE 就作废了。
            if self.odom is not None:
                err = abs(self._angle_diff(self.odom[2], self.spin_target_yaw))
                if err <= math.radians(self.spin_tol_deg):
                    self._spin_finish(None)
                    return
            if self._now() > self.spin_stop_deadline:
                self._spin_finish('到位超时')
                return
            return
        elif self.phase == 'waiting':
            if self._now() < self.deadline:   # 还没到时间，继续等
                return
            self.phase = 'stepping'
        elif self.phase == 'gimbal':
            # 等到位：
            #   绝对 gimbal  → 三轴全部进容差才放行；
            #   单轴相对指令 → 只盯被命令的那一根轴。
            # 不返回时 phase 已经是 'stepping'，本拍就直接走下面的 while 继续下一条。
            if self._gimbal_wait_all:
                errs = [self.gimbal_actual[i] - self._gimbal_wait_targets[i]
                        for i in range(3)]
                if all(abs(e) <= self._gimbal_wait_tol for e in errs):
                    self.phase = 'stepping'
                elif self._now() > self.gimbal_deadline:
                    idx = max(range(3), key=lambda i: abs(errs[i]))
                    label = ('yaw', 'lift', 'extend')[idx]
                    self._publish_state(
                        f'云台三轴到位超时：最差 {label} 目标 '
                        f'{self._gimbal_wait_targets[idx]:+.1f}°，实测 '
                        f'{self.gimbal_actual[idx]:+.1f}°（差 {errs[idx]:+.1f}°，'
                        f'容差 ±{self._gimbal_wait_tol:.1f}°），继续执行后续指令')
                    self.get_logger().warning(
                        f'云台三轴到位超时：{label} 差 {errs[idx]:+.1f}°')
                    self.phase = 'stepping'
                else:
                    return
            else:
                idx = self._gimbal_wait_axis
                if 0 <= idx < 3:
                    label = ('yaw', 'lift', 'extend')[idx]
                    err = self.gimbal_actual[idx] - self._gimbal_wait_deg
                    # lead 放行：yaw 按"还剩多久"判定，但 ext 必须先收住 ——
                    # 否则第二段把 ext 目标改成 extend_deg 时它还在往 retract 收，
                    # 会中途掉头（收一半又伸出去，看着像来回震荡）。
                    # lift 不参与判定：place_tray 两段的 lift 目标相同，不会掉头，
                    # 等它纯属白等。
                    others_ok = True
                    # yaw 真到位了当然也算通过（lead 模式下 _gimbal_wait_tol 可能是
                    # 0，只按角度判会永远等不到；按时间判又需要 yaw 还在动，
                    # 已经停住时就永远不满足 → 白等到超时，表现是整个序列卡住）。
                    yaw_ok = abs(err) <= max(self._gimbal_wait_tol,
                                             self.gimbal_tol_deg)
                    if self._gimbal_wait_lead:
                        elapsed = self._now() - self._gimbal_wait_t0
                        # ① ext 收住了吗？（到位 / 顶住不动 / 等得太久）
                        e_ext = abs(self.gimbal_actual[2]
                                    - self._gimbal_wait_targets[2])
                        if e_ext > max(self.gimbal_tol_deg, 8.0):
                            stuck = (elapsed > 0.3
                                     and abs(self._gimbal_rates[2]) < 20.0)
                            if not stuck and elapsed <= 1.2:
                                others_ok = False
                        # ② yaw 按"还要多久转完"放行：剩余角度 ÷ 实测转速。
                        #    转速还没建立（刚下发）时不算，避免一上来就放行。
                        rate = abs(self._gimbal_rates[0])
                        if (self._gimbal_wait_lead_s is not None
                                and rate >= 30.0):
                            if abs(err) / rate <= self._gimbal_wait_lead_s:
                                yaw_ok = True
                    if yaw_ok and others_ok:
                        if self._gimbal_wait_lead:
                            rate = max(abs(self._gimbal_rates[0]), 1.0)
                            self._publish_state(
                                f'云台 {label} 还差 {abs(err):.1f}°'
                                f'（约 {abs(err) / rate:.2f}s），'
                                '符合提前量 → 开始伸 ext')
                        self.phase = 'stepping'
                    elif self._now() > self.gimbal_deadline:
                        if self._gimbal_wait_lead:
                            # 本来就没打算等到位（等的是"进 lead 度内"），走到
                            # 超时只说明这段转得比预期慢，直接开始下一段。
                            why = (f'{label} 差 {err:+.1f}°'
                                   if abs(err) > self._gimbal_wait_tol
                                   else '另两轴还没到位')
                            self._publish_state(
                                f'云台提前放行超时（{why}），直接继续后续指令')
                            self.get_logger().warning(
                                f'云台提前放行超时（{why}）')
                        else:
                            self._publish_state(
                                f'云台 {label} 到位超时：目标 '
                                f'{self._gimbal_wait_deg:+.1f}°'
                                f'，实测 {self.gimbal_actual[idx]:+.1f}°'
                                f'（差 {err:+.1f}°，'
                                f'容差 ±{self._gimbal_wait_tol:.1f}°），继续执行后续指令')
                            self.get_logger().warning(
                                f'云台 {label} 到位超时（差 {err:+.1f}°）')
                        self.phase = 'stepping'
                    else:
                        return
                else:
                    self.phase = 'stepping'
        elif self.phase == 'vision':
            # 等常驻视觉进程回一条带 ok 字段的结果。中途的 {"ready": true} 只是
            # 通知"摄像头开好了"，跳过继续等。
            message = self._vision_take_message()
            while message is not None and 'ok' not in message:
                message = self._vision_take_message()
            if message is None:
                if self._now() > self._vision_deadline:
                    self._vision_stop()
                    self._publish_state(
                        f'[{self.index+1}/{len(self.commands)}] 视觉等待超时'
                        '（已取消当前业务）——继续执行后续指令')
                else:
                    return
                self.phase = 'stepping'
            else:
                debug = self._vision_debug
                label = self._vision_label
                self._vision_label = 'color_pick'
                self._vision_color = None
                self._vision_debug = False
                if debug:
                    # track_debug 只在超时/被停止时才有结果，没有"对中完成"这回事，
                    # 不能走 color_pick 的对中后自动前伸逻辑。
                    self._publish_state(
                        f'[{self.index+1}/{len(self.commands)}] 跟踪调试结束'
                        f'（{message.get("reason", "ok")}）')
                    self.phase = 'stepping'
                else:
                    self._apply_vision_result(message, label)

        # 连续执行：不阻塞的指令（舵机/云台/注释…）一条接一条，遇到阻塞的（走/转/延时）就停下等
        while self.phase == 'stepping':
            self.index += 1
            if self.index >= len(self.commands):
                self._finish()
                return
            self._execute(self.commands[self.index])
            if self.phase in ('moving', 'turning'):
                # 从这一条开始计时。本阶段结束/转段时会重新计时。
                self.move_deadline = self._now() + self.arrive_timeout_s
            else:
                self.move_deadline = 0.0

    def _execute(self, cmd: dict):
        """执行一条指令。返回后 self.phase 会是：
           - moving/turning/waiting：阻塞型，等完成
           - stepping：非阻塞型，继续下一条
        moving 到位后若还要转，会由 _tick 转成 settling → turning。
        """
        self._probe_start(cmd)      # 顺便把上一条的耗时/行程/反向次数打出来
        # 默认要求位置和朝向都到位；goto 可以显式关掉朝向等待。
        self.wait_yaw = True
        name = cmd.get('cmd')
        if name == 'move':            # 前进/后退
            d = float(cmd.get('dist_m', 0.0))
            self.tx += d * math.cos(self.tyaw)
            self.ty += d * math.sin(self.tyaw)
            # 行进段锁住出发时的车头朝向，只平移不转（tyaw 本身没变）。
            self.move_yaw = self._hold_yaw()
            self._publish_pose(self.tx, self.ty, self.move_yaw)
            self._publish_state(f'[{self.index+1}/{len(self.commands)}] 前进 {d:+.2f}m')
            self.phase = 'moving'
        elif name == 'strafe':        # 横向平移（正=左）
            d = float(cmd.get('dist_m', 0.0))
            self.tx += d * math.cos(self.tyaw + math.pi / 2.0)
            self.ty += d * math.sin(self.tyaw + math.pi / 2.0)
            self.move_yaw = self._hold_yaw()
            self._publish_pose(self.tx, self.ty, self.move_yaw)
            self._publish_state(f'[{self.index+1}/{len(self.commands)}] 横移 {d:+.2f}m')
            self.phase = 'moving'
        elif name == 'turn':          # 原地转：位置不变，直接进转向段
            d = math.radians(float(cmd.get('deg', 0.0)))
            self.tyaw += d
            self._publish_pose(self.tx, self.ty, self.tyaw)
            self._publish_state(f'[{self.index+1}/{len(self.commands)}] 转向 {cmd.get("deg", 0):+.0f}°')
            self.yaw_stable_since = 0.0
            self.phase = 'turning'
        elif name == 'spin_scan':     # 原地慢速旋转：雷达边走边扫，转完自动停
            self._spin_start(cmd)
        elif name == 'goto':          # 绝对位姿（里程计世界系，米/度）
            self.tx = float(cmd.get('x_m', self.tx))
            self.ty = float(cmd.get('y_m', self.ty))
            if cmd.get('yaw_deg') is not None:
                self.tyaw = math.radians(float(cmd['yaw_deg']))
            # 中间航点 arrive_yaw=False：只走平移段，不转向、也不等朝向
            self.wait_yaw = bool(cmd.get('arrive_yaw', True))
            # 第一段：位置去终点，朝向锁在出发朝向 → 先走到，再转
            self.move_yaw = self._hold_yaw()
            self._publish_pose(self.tx, self.ty, self.move_yaw)
            self._publish_state(
                f'[{self.index+1}/{len(self.commands)}] 去 '
                f'({self.tx:+.2f},{self.ty:+.2f})m '
                f'{math.degrees(self.tyaw):+.0f}°')
            self.phase = 'moving'
        elif name == 'delay':         # 原地等待
            self.deadline = self._now() + float(cmd.get('ms', 0)) / 1000.0
            self._publish_state(f'[{self.index+1}/{len(self.commands)}] 等待 {cmd.get("ms", 0)}ms')
            self.phase = 'waiting'
        elif name == 'init':          # 直接写里程计：当下车所在处 = 给定 odom
            try:
                ix = float(cmd['x_m'])
                iy = float(cmd['y_m'])
            except (KeyError, TypeError, ValueError):
                self._publish_state(
                    f'[{self.index+1}/{len(self.commands)}] init 需要 x_m,y_m，跳过')
                self.phase = 'stepping'
                return
            raw_yaw = cmd.get('yaw_deg')
            try:
                iyaw = (None if raw_yaw in (None, '')
                        else math.radians(float(raw_yaw)))
            except (TypeError, ValueError):
                self._publish_state(
                    f'[{self.index+1}/{len(self.commands)}] init 的 yaw_deg 无效'
                    f'（{raw_yaw!r}），跳过')
                self.phase = 'stepping'
                return
            self._init_target = (ix, iy, iyaw)
            try:
                init_timeout = float(cmd.get('timeout_s', 3.0))
            except (TypeError, ValueError):
                init_timeout = 3.0
            self._init_deadline = self._now() + max(0.5, init_timeout)
            self._init_last_pub = 0.0
            self._publish_state(
                f'[{self.index+1}/{len(self.commands)}] 里程计初始化 → '
                f'({ix:+.3f},{iy:+.3f})m '
                + ('保持当前航向' if iyaw is None
                   else f'{math.degrees(iyaw):+.1f}°'))
            self.phase = 'odom_init'
        elif name == 'gimbal':        # 云台三轴绝对角（默认阻塞等到位）
            a = Float32MultiArray()
            a.data = [float(cmd.get('yaw_deg', 0.0)),
                      float(cmd.get('lift_deg', 0.0)),
                      float(cmd.get('extend_deg', 0.0))]
            self._pub_gimbal.publish(a)
            self.gimbal_target = list(a.data)   # 绝对指令：镜像直接对齐
            self._gimbal_keepalive_deadline = self._now() + self.gimbal_keepalive_s

            # 默认等三轴到位再执行下一条：后面经常紧跟 color_pick（开摄像头）
            # 或合夹爪，云台还在几百度的路上就开始下一步，会拍空/夹空。
            # 大角度移动需要更长的等待上限，用 gimbal_abs_arrive_timeout_s。
            if cmd.get('wait', True):
                try:
                    tol = abs(float(cmd['tol_deg']))
                except (KeyError, TypeError, ValueError):
                    tol = self.gimbal_tol_deg
                try:
                    timeout = float(cmd['timeout_ms']) / 1000.0
                except (KeyError, TypeError, ValueError):
                    timeout = self.gimbal_abs_timeout_s
                # 提前放行（place_tray 用它把"伸 ext"和"转 yaw"叠起来）：
                #   lead_deg —— yaw 进到这么多度内就放行（老写法，写死角度）；
                #   lead_s   —— yaw **还剩多少秒**就放行。
                # 两个任一满足即放行。按秒算是因为 yaw 跑满 1180°/s 时 50° 只有
                # 40ms，"按角度"的提前量等于没有。
                # ⚠ 只有指令里**显式写了**才走提前放行（place_tray 宏会自己带上）。
                #   不能拿 place_tray_extend_lead_s 当默认值兜底 —— 那样序列里每一条
                #   普通 gimbal（比如回位 (0,800,200)）都会变成"yaw 快到了就走"，
                #   上一段还没走完就被下一条改目标，ext 就会掉头来回跑。
                try:
                    lead = abs(float(cmd['lead_deg']))
                except (KeyError, TypeError, ValueError):
                    lead = None
                if lead is not None and lead <= 0.0:
                    lead = None        # 0 = 不等提前，退回"三轴到位"
                try:
                    lead_s = abs(float(cmd['lead_s']))
                except (KeyError, TypeError, ValueError):
                    lead_s = None
                if lead_s is not None and lead_s <= 0.0:
                    lead_s = None
                self._gimbal_wait_targets = list(a.data)
                self.gimbal_deadline = self._now() + max(0.0, timeout)
                self._gimbal_wait_t0 = self._now()
                if lead is not None or lead_s is not None:
                    # 提前放行最多再等 4s：yaw 卡住 / 目标不可达时不要在 20s 的
                    # 绝对到位超时上干等（那段时间整个序列是停住的）。
                    self.gimbal_deadline = min(self.gimbal_deadline,
                                               self._now() + 4.0)
                    self._gimbal_wait_all = False
                    self._gimbal_wait_lead = True
                    self._gimbal_wait_axis = 0
                    self._gimbal_wait_deg = a.data[0]
                    self._gimbal_wait_tol = lead if lead is not None else 0.0
                    self._gimbal_wait_lead_s = lead_s
                    how = (f'yaw 转到差 {lead:.0f}°' if lead is not None
                           else f'yaw 预计还剩 {lead_s:.2f}s')
                    if lead is not None and lead_s is not None:
                        how += f'（或剩 {lead_s:.2f}s）'
                    self._publish_state(
                        f'[{self.index+1}/{len(self.commands)}] 云台 '
                        f'yaw={a.data[0]:+.1f}° lift={a.data[1]:+.1f}° '
                        f'ext={a.data[2]:+.1f}°，{how}就伸 ext')
                else:
                    self._gimbal_wait_all = True
                    self._gimbal_wait_lead = False
                    self._gimbal_wait_lead_s = None
                    self._gimbal_wait_tol = tol
                    self._publish_state(
                        f'[{self.index+1}/{len(self.commands)}] 云台 '
                        f'yaw={a.data[0]:+.1f}° lift={a.data[1]:+.1f}° '
                        f'ext={a.data[2]:+.1f}°，等到位（±{tol:.1f}°）')
                self.phase = 'gimbal'
            else:
                self._gimbal_wait_all = False
                self._gimbal_wait_lead = False
                self._gimbal_wait_lead_s = None
                self._publish_state(
                    f'[{self.index+1}/{len(self.commands)}] 云台 '
                    f'yaw={a.data[0]}° lift={a.data[1]}°')
                # "wait": false → 不阻塞：phase 保持 stepping
        elif name in ('gimbal_yaw', 'gimbal_lift', 'gimbal_ext'):
            # 单轴相对微调：只改一个轴，量是"相对当前角度加多少"。
            # 典型用法：color_pick 用视觉把物料吊到正上方之后，不需要知道 yaw
            # 具体是多少，只补一个 lift/extend 的量把夹爪降到抓取高度。
            #
            # 阻塞：发完目标进入 phase='gimbal'，等 /gimbal_state 的实测角进容差
            # 才放行下一条。所以后面不用再写 delay，也不会出现"云台还没降下去
            # 夹爪就合上了"。超时只报警、继续往下走。
            axis, label = {'gimbal_yaw': (0, 'yaw'),
                           'gimbal_lift': (1, 'lift'),
                           'gimbal_ext': (2, 'extend')}[name]
            try:
                delta = float(cmd.get('delta_deg', 0.0))
            except (TypeError, ValueError):
                delta = 0.0
            try:
                tol = abs(float(cmd['tol_deg']))
            except (KeyError, TypeError, ValueError):
                tol = self.gimbal_tol_deg
            try:
                timeout = float(cmd['timeout_ms']) / 1000.0
            except (KeyError, TypeError, ValueError):
                timeout = self.gimbal_timeout_s

            target = self._gimbal_target()
            target[axis] += delta
            a = Float32MultiArray()
            a.data = list(target)
            self._pub_gimbal.publish(a)
            self.gimbal_target = list(target)
            self._gimbal_keepalive_deadline = self._now() + self.gimbal_keepalive_s

            self._gimbal_wait_all = False
            self._gimbal_wait_lead = False
            self._gimbal_wait_lead_s = None
            self._gimbal_wait_axis = axis
            self._gimbal_wait_deg = target[axis]
            self._gimbal_wait_tol = tol
            self.gimbal_deadline = self._now() + max(0.0, timeout)
            self._gimbal_wait_t0 = self._now()
            self._publish_state(
                f'[{self.index+1}/{len(self.commands)}] 云台 {label} '
                f'{delta:+.1f}° → {target[axis]:+.1f}°，等到位（±{tol:.1f}°）')
            self.phase = 'gimbal'
        elif name == 'place_tray':    # 放到载物盘：先收 ext → 转 yaw/lift → 再伸出
            # 抓完料时云台可能停在任意姿态（视觉跟随把三轴都带走了），所以在这里
            # 按实测姿态展开成基本指令，从哪儿开始都能跑。
            # 为什么串行而不是三轴齐动：ext 伸到最外时力臂最长，yaw 转大角度的
            # 转动惯量最大，带料就会抖；而且 ext 没走完时还会拖慢 yaw。
            try:
                steps = self._macro_place_tray(cmd)
            except (KeyError, ValueError) as error:
                self._publish_state(
                    f'[{self.index+1}/{len(self.commands)}] place_tray：{error}，跳过')
                return
            self.commands[self.index + 1:self.index + 1] = steps
            self._publish_state(
                f'[{self.index+1}/{len(self.commands)}] 放到载物盘：转 '
                f'yaw={float(steps[-1]["yaw_deg"]):+.0f}°（同时收 ext，'
                f'yaw 快到位时提前伸出）')
        elif name == 'tray_slot':    # 载物盘转到第 N 个料位（角度查 vehicle.yaml）
            try:
                n = int(self._resolve_token(cmd.get('number'), 'number'))
            except (KeyError, ValueError) as error:
                self._publish_state(
                    f'[{self.index+1}/{len(self.commands)}] tray_slot：参数无效'
                    f'（{error}），跳过')
                return
            if not 1 <= n <= 3:
                self._publish_state(
                    f'[{self.index+1}/{len(self.commands)}] tray_slot：料位 {n} 越界'
                    '（只能 1~3），跳过')
                return
            deg = float(self.get_parameter(f'tray_slot{n}_deg').value)
            self.servo[1] = deg                     # 载物盘 = 舵机组第 2 个
            smsg = Float32MultiArray()
            smsg.data = list(self.servo)            # 整组下发，避免缺值
            self._pub_servo.publish(smsg)
            self._publish_state(
                f'[{self.index+1}/{len(self.commands)}] 载物盘 -> 料位{n} ({deg}°)')
        elif name in ('gripper', 'plate', 'cam'):   # 三个舵机
            idx = {'gripper': 0, 'plate': 1, 'cam': 2}[name]
            self.servo[idx] = float(cmd.get('deg', 0.0))
            s = Float32MultiArray()
            s.data = list(self.servo)               # 整组下发，避免缺值
            self._pub_servo.publish(s)
            self._publish_state(f'[{self.index+1}/{len(self.commands)}] {name}={self.servo[idx]}°')
        elif name == 'enable':        # 使能/失能
            b = Bool()
            b.data = bool(cmd.get('en', True))
            self._pub_enable.publish(b)
            self._publish_state(f'[{self.index+1}/{len(self.commands)}] 使能={b.data}')
        elif name == 'calibrate':     # 圆环工位视觉矫正（统一视觉节点执行）
            try:
                rx = float(cmd.get('x_m'))
                ry = float(cmd.get('y_m'))
            except (TypeError, ValueError):
                self._publish_state(
                    f'[{self.index+1}/{len(self.commands)}] calibrate 需要 x_m,y_m'
                    f'（车体对准后应处的里程计坐标），参数缺失，跳过')
                return
            vargs = {'x_m': rx, 'y_m': ry}
            # 可选：中间圆环的目标像素 / 单次超时。不写就用 calibrate.json 的默认值。
            for key in ('target_x', 'target_y', 'timeout_s'):
                if key in cmd and cmd[key] not in (None, ''):
                    vargs[key] = cmd[key]
            # 可选 yaw：写了就把校准后车体航向（里程计系，度）一并锚定；不写就
            # 沿用 calibrate.json 的 align_yaw_deg（空 = 只修位置不修航向）。
            # 显式写空串/None = 强制不修航向，覆盖 JSON 里的旧值。
            # 先解析完再置 _vision_expected：解析失败时不能留下挂起状态。
            if 'yaw_deg' in cmd or 'align_yaw_deg' in cmd:
                raw_yaw = cmd.get('yaw_deg', cmd.get('align_yaw_deg'))
                if raw_yaw in (None, ''):
                    vargs['align_yaw_deg'] = ''
                else:
                    try:
                        vargs['align_yaw_deg'] = float(raw_yaw)
                    except (TypeError, ValueError):
                        self._publish_state(
                            f'[{self.index+1}/{len(self.commands)}] calibrate 的 '
                            f'yaw_deg 无效（{raw_yaw!r}），跳过')
                        return
            if isinstance(cmd.get('args'), dict):
                vargs.update(cmd['args'])
            self._fix_result = None
            self._vision_expected = 'calibrate'
            self._vision_command('calibrate', vargs)
            self._fix_deadline = self._now() + self.calibrate_timeout_s
            self._publish_state(
                f'[{self.index+1}/{len(self.commands)}] 圆环视觉矫正 → '
                f'({rx:+.3f},{ry:+.3f})m，识别对位中…')
            self.phase = 'fixing'
        elif name == 'color_pick':     # 按颜色跟随物料：open / close / 1~6
            raw = cmd.get('color')
            token = str(raw).strip().lower() if raw is not None else ''
            if token in ('open', 'close'):
                if token == 'open':
                    # 摄像头由 vision_node 开机预热，这里只确认节点在线。
                    self._vision_start()
                    self._publish_state(
                        f'[{self.index+1}/{len(self.commands)}] 视觉节点就绪，'
                        '摄像头常开（不阻塞）')
                else:
                    self._vision_stop()
                    self._publish_state(
                        f'[{self.index+1}/{len(self.commands)}] 已停止当前视觉业务')
                return

            try:
                color = self._resolve_token(raw, 'color')
                if isinstance(color, str) and color.isdigit():
                    color = int(color)
                if isinstance(color, int) and not 1 <= color <= 6:
                    raise ValueError(f'颜色编号 {color} 越界（只能 1~6）')
            except (KeyError, ValueError) as error:
                self._publish_state(
                    f'[{self.index+1}/{len(self.commands)}] color_pick：{error}，跳过')
                return

            if not self._vision_start():
                self._publish_state(
                    f'[{self.index+1}/{len(self.commands)}] color_pick：视觉进程启动失败，跳过')
                return
            try:
                timeout = float(cmd.get('timeout_s', 60.0))
            except (TypeError, ValueError):
                timeout = 60.0
            request = {'cmd': 'pick', 'color': int(color), 'timeout_s': timeout}
            # 静止前置时间：默认取 vision_still_time_s，序列里写 still_time 可覆盖。
            # 转盘不停时设 0 → 检测到就开始跟，省掉 0.3s 的等待。
            try:
                request['still_time'] = float(cmd['still_time'])
            except (KeyError, TypeError, ValueError):
                try:
                    request['still_time'] = float(
                        self.get_parameter('vision_still_time_s').value)
                except Exception:  # noqa: BLE001 - 参数缺失就用视觉端默认值
                    pass
            self._vision_expected = 'color_pick'
            self._vision_label = 'color_pick'
            if not self._vision_send(request):
                self._publish_state(
                    f'[{self.index+1}/{len(self.commands)}] color_pick：'
                    '给视觉进程发请求失败，跳过')
                return
            self._vision_color = color
            self._vision_debug = False
            # 冷启动（open 没写、这一条才把进程点起来）要多等摄像头和畸变映射，
            # 所以截止时间给 15s 余量；正常 open 过之后只等 timeout。
            self._vision_deadline = self._now() + timeout + 15.0
            self._publish_state(
                f'[{self.index+1}/{len(self.commands)}] color_pick {color}：'
                '等待云台跟随对中…')
            self.phase = 'vision'
        elif name == 'track_debug':
            # 纯调参：一直跟随该颜色，不判"对准完成"，直到点■停止 / 超时。
            # 视觉端每秒重读 config/track_pid.json，上位机 PID 页拖滑块即时生效。
            raw = cmd.get('color')
            try:
                color = self._resolve_token(raw, 'color')
                if isinstance(color, str) and color.isdigit():
                    color = int(color)
                if not isinstance(color, int) or not 1 <= color <= 6:
                    raise ValueError(f'颜色编号 {color} 越界（只能 1~6）')
            except (KeyError, ValueError) as error:
                self._publish_state(
                    f'[{self.index+1}/{len(self.commands)}] track_debug：{error}，跳过')
                return
            if not self._vision_start():
                self._publish_state(
                    f'[{self.index+1}/{len(self.commands)}] track_debug：视觉进程启动失败，跳过')
                return
            try:
                timeout = float(cmd.get('timeout_s', 600.0))
            except (TypeError, ValueError):
                timeout = 600.0
            request = {'cmd': 'debug', 'color': int(color), 'timeout_s': timeout}
            try:
                request['still_time'] = float(cmd['still_time'])
            except (KeyError, TypeError, ValueError):
                pass
            self._vision_expected = 'track_debug'
            self._vision_label = 'track_debug'
            if not self._vision_send(request):
                self._publish_state(
                    f'[{self.index+1}/{len(self.commands)}] track_debug：'
                    '给视觉进程发请求失败，跳过')
                return
            self._vision_color = color
            self._vision_debug = True
            self._vision_deadline = self._now() + timeout + 15.0
            self._publish_state(
                f'[{self.index+1}/{len(self.commands)}] 跟踪调试：颜色 {color}，'
                f'一直跟随（最长 {timeout:.0f}s）——上位机 PID 页拖滑块实时调参，'
                '点■停止结束')
            self.phase = 'vision'
        elif name == 'vision_put':     # 盲放之后：用圆环做视觉闭环，把环心对到固定像素
            try:
                timeout = float(cmd.get('timeout_s', 45.0))
            except (TypeError, ValueError):
                timeout = 45.0
            vargs = {}
            for key in ('ring', 'target_x', 'target_y', 'dry_run',
                        # 闭环起点/学习位姿：盲放三轴输入 + 是否使用上次结果
                        'yaw_deg', 'lift_deg', 'extend_deg',
                        'use_last', 'pose_key', 'start_tol_deg',
                        'start_timeout_s', 'start_save'):
                if key in cmd and cmd[key] is not None:
                    vargs[key] = cmd[key]
            if isinstance(cmd.get('args'), dict):
                vargs.update(cmd['args'])
            # 序列里显式写了 timeout_s 才覆盖；否则用 vision_put.json 的 timeout，
            # 和独立运行 vision_put_align.py 的行为保持一致。
            if 'timeout_s' in cmd:
                vargs['timeout_s'] = timeout
            self._vision_expected = 'vision_put'
            self._vision_label = 'vision_put'
            self._vision_command('vision_put', vargs)
            self._vision_color = None
            self._vision_debug = False
            self._vision_deadline = self._now() + timeout + 10.0
            self._publish_state(
                f'[{self.index+1}/{len(self.commands)}] vision_put：'
                '等云台停稳 → 圆环对到目标像素…')
            self.phase = 'vision'
        elif name in ('number_put', 'double_put'):   # 按环号放置 / 叠放
            layer = 1 if name == 'double_put' else 0
            # double_put 显式三轴模式：暂存区按输入位姿放，优先用 vision_put
            # 记录的该工位最终位姿，再减三轴偏移；不再依赖 place_ringN 表。
            explicit = (name == 'double_put' and any(
                cmd.get(axis) not in (None, '')
                for axis in ('yaw_deg', 'lift_deg', 'extend_deg')))
            if explicit:
                place = self._explicit_place_cmd(cmd, layer)
                number = None
            else:
                try:
                    number = int(self._resolve_token(cmd.get('number'), 'number'))
                except (KeyError, ValueError) as error:
                    self._publish_state(
                        f'[{self.index+1}/{len(self.commands)}] {name}：'
                        f'参数无效（{error}），跳过')
                    return
                if not 1 <= number <= 3:
                    self._publish_state(
                        f'[{self.index+1}/{len(self.commands)}] {name}：'
                        f'环号 {number} 越界（只能 1~3），跳过')
                    return
                place = self._ring_place_cmd(number, layer)
            expanded = self._macro_pick(place, 'place')
            self.commands[self.index + 1:self.index + 1] = expanded
            if explicit:
                detail = ('显式三轴'
                          f'（yaw={place["yaw_deg"]:.1f}° '
                          f'lift={place["lift_deg"]:.1f}° '
                          f'ext={place["extend_deg"]:.1f}°）')
            else:
                detail = f'环{number} 层{layer}'
            self._publish_state(
                f'[{self.index+1}/{len(self.commands)}] {name} → {detail}，'
                f'执行 place 宏')
        elif name == 'script':
            wait = bool(cmd.get('wait', True))
            if self._start_proc(cmd, 'script'):
                n = self.index + 1
                if wait:
                    self._publish_state(f'[{n}/{len(self.commands)}] 运行程序（等待结束）')
                    self.phase = 'proc'
                else:
                    self._publish_state(f'[{n}/{len(self.commands)}] 启动程序（后台）')
            else:
                self._publish_state(f'[{self.index+1}/{len(self.commands)}] 程序没启动起来，跳过')
        elif name == 'align':
            if self._start_proc(cmd, 'align'):
                self._publish_state(f'[{self.index+1}/{len(self.commands)}] 视觉校准：运行程序…')
                self.phase = 'proc'
            else:
                self._publish_state(f'[{self.index+1}/{len(self.commands)}] 视觉校准程序没启动，跳过')
        elif name == 'vision_pick':
            if self._start_proc(cmd, 'vision_pick'):
                self._publish_state(f'[{self.index+1}/{len(self.commands)}] 视觉识别物料…')
                self.phase = 'proc'
            else:
                self._publish_state(f'[{self.index+1}/{len(self.commands)}] 视觉识别程序没启动，跳过')
        elif name == 'comment':       # 注释，跳过
            self._publish_state(f'[{self.index+1}/{len(self.commands)}] 注释: {cmd.get("text", "")}')
        else:
            # 只写 ROS 日志的话，上位机状态栏一片正常，看起来像"这条指令执行了
            # 但没动静"（比如新加的宏在旧节点上跑）。推到 /motion_state 让人一眼
            # 看见是"节点不认识这条指令"，多半是 motion_planner 没重启。
            self._publish_state(
                f'[{self.index+1}/{len(self.commands)}] 未知指令 {name!r}，跳过'
                '（motion_planner 是不是还没重启？）')
            self.get_logger().warning(f'未知指令被跳过: {cmd}')

    # ---------------- 抓取 / 放置宏 ----------------

    def _expand_macros(self, commands: list) -> list:
        """把 pick / place 这类"一条顶好几条"的宏展开成基本指令。

        展开放在加载时做，状态机就不需要认识宏，也方便上位机把展开后的
        完整动作显示出来（可选）。
        """
        out = []
        for cmd in commands:
            if not isinstance(cmd, dict):
                continue
            name = cmd.get('cmd')
            if name in ('pick', 'place'):
                out.extend(self._macro_pick(cmd, name))
            else:
                out.append(cmd)
        return out

    def _macro_place_tray(self, cmd: dict) -> list:
        """放到载物盘（**执行时**展开；yaw 与 ext 收回同时开始）。

        yaw_deg / lift_deg / extend_deg   最终放置位姿（可写 $b1p1$ 占位符）
        retract_deg                       转 yaw 期间 ext 先收到哪个角度
                                          （默认取参数 place_tray_retract_extend_deg）

        1. 一条 gimbal 指令同时下发 yaw/lift 目标和 ext=retract：
           yaw 开始转的同时 ext 就往回收。ext 行程短、速度上限高（调参 0x16），
           通常 0.3~0.5s 就收完，而 yaw 要转好几百度要好几秒，所以绝大部分
           转动时间里力臂都是短的 —— 既不像齐动那样一直吊着长臂抖，也不用像
           "先收完再转"那样多等一个 ext 行程。
           **不等 yaw 到位**：只剩 place_tray_extend_lead_s 秒就放行。
        2. 再把 ext 伸到 extend_deg。这一步和 yaw 最后那一小段叠在一起，
           yaw 到位和 ext 伸到位几乎同时收工 —— 省掉"转完了再干等一个 ext 行程"。

        提前量按**秒**算（lead_s），不按角度：yaw 跑满 1180°/s 时 50° 只有
        40ms，写死角度等于没提前。放行条件是"剩余角度 ÷ 实测转速 ≤ lead_s"，
        lead_s 填 ext 从 retract 到 extend_deg 的耗时（略小一点）即可。

        放行还要求 lift/ext 真的到位 —— 否则第二段把 ext 目标改成 extend_deg
        时，ext 可能还在往 retract 收，会中途掉头（收一半又伸出去，看着像来回
        震荡）。第二条等三轴 ±tol 到位；两条都是绝对角度，所以从视觉跟随停在
        任意姿态都能直接跑。
        """
        yaw = float(self._resolve_token(cmd.get('yaw_deg', 0.0), 'yaw_deg'))
        lift = float(self._resolve_token(cmd.get('lift_deg', 0.0), 'lift_deg'))
        ext = float(self._resolve_token(cmd.get('extend_deg', 0.0), 'extend_deg'))
        try:
            retract = float(cmd['retract_deg'])
        except (KeyError, TypeError, ValueError):
            retract = float(
                self.get_parameter('place_tray_retract_extend_deg').value)
        try:
            lead = abs(float(cmd['lead_deg']))
        except (KeyError, TypeError, ValueError):
            lead = abs(float(
                self.get_parameter('place_tray_extend_lead_deg').value))
        try:
            lead_s = abs(float(cmd['lead_s']))
        except (KeyError, TypeError, ValueError):
            lead_s = abs(float(
                self.get_parameter('place_tray_extend_lead_s').value))

        steps = [{'cmd': 'gimbal', 'yaw_deg': yaw, 'lift_deg': lift,
                  'extend_deg': retract}]
        if abs(ext - retract) > self.gimbal_tol_deg:
            # 有第二段才允许提前放行；只有一段时必须等 yaw 真正到位，
            # 否则序列结束时 yaw 会停在差一截的地方。
            if lead > 0.0:
                steps[0]['lead_deg'] = lead
            if lead_s > 0.0:
                steps[0]['lead_s'] = lead_s
            steps.append({'cmd': 'gimbal', 'yaw_deg': yaw, 'lift_deg': lift,
                          'extend_deg': ext})
        return steps

    @staticmethod
    def _macro_pick(cmd: dict, kind: str) -> list:
        """抓取宏的具体动作序列。

        参数（都有默认值，节点动作序列里可以只填想改的）：
          yaw_deg / lift_deg / extend_deg  抓取/放置位姿
          safe_lift_deg                    仅 pick 使用：抬起后的安全高度（默认 0）
          gripper_open / gripper_close     夹爪张开/夹紧角度（默认 120 / 35）
          settle_ms                        每个阶段等待时间（默认 800ms）
        """
        yaw = float(cmd.get('yaw_deg', 0.0))
        lift = float(cmd.get('lift_deg', 0.0))
        safe = float(cmd.get('safe_lift_deg', 0.0))
        ext = float(cmd.get('extend_deg', 0.0))
        g_open = float(cmd.get('gripper_open', 140.0))
        g_close = float(cmd.get('gripper_close', 35.0))
        settle = int(cmd.get('settle_ms', 800))

        def gimbal(deg_lift):
            return {'cmd': 'gimbal', 'yaw_deg': yaw,
                    'lift_deg': deg_lift, 'extend_deg': ext}

        def grip(deg):
            return {'cmd': 'gripper', 'deg': deg}

        def wait(ms=settle):
            return {'cmd': 'delay', 'ms': ms}

        if kind == 'pick':
            return [
                grip(g_open),
                gimbal(safe), wait(),
                gimbal(lift), wait(),
                grip(g_close), wait(),
                gimbal(safe),
            ]
        # place：直接到放置位 → 张爪。不再插"安全高度"中转，也不在宏末尾
        # 自动抬回；需要抬起/收回就在序列里紧跟一条 gimbal_lift。
        return [
            gimbal(lift), wait(),
            grip(g_open), wait(),
        ]

    # ---------------- 子程序（script / align / vision_pick） ----------------

    def _start_proc(self, cmd: dict, kind: str) -> bool:
        """启动一条指令对应的子程序。返回 False = 没启动（状态机跳过这条）。"""
        program = str(cmd.get('program') or
                      self.get_parameter('vision_program').value or '').strip()
        args = cmd.get('args')
        if args is None:
            args = self.get_parameter('vision_args').value or ''
        if isinstance(args, (list, tuple)):
            argv = [str(a) for a in args]
        else:
            argv = shlex.split(str(args))
        # 路径参数允许写 $HOME / ~（vehicle.yaml 里的 vision_args 就是这么配的），
        # 只展开第一个参数；后面的普通参数保持原样，避免把内容里的 $ 当成变量。
        if argv:
            argv[0] = os.path.expandvars(os.path.expanduser(argv[0]))

        cwd = str(cmd.get('cwd') or
                  self.get_parameter('vision_cwd').value or '').strip() or None
        if cwd:
            cwd = os.path.expandvars(os.path.expanduser(cwd))
        if not program:
            self.get_logger().warning(f'{kind}: 没有配置 program，跳过')
            return False
        program = os.path.expandvars(os.path.expanduser(program))

        # 同一时刻只保留一个子程序：上一条还是后台模式没退出时，先收掉，
        # 否则 _proc 被覆盖，旧进程就再也停不下来了。
        if self._proc is not None:
            self._kill_proc()

        env = os.environ.copy()
        env.setdefault('PYTHONUNBUFFERED', '1')   # 让脚本 print 立刻出来
        try:
            self._proc = subprocess.Popen(
                [program, *argv], cwd=cwd, env=env,
                stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                text=True, bufsize=1,
            )
        except Exception as e:  # noqa: BLE001 - 路径错/没权限都不该拖垮状态机
            self._proc = None
            self.get_logger().error(f'{kind}: 启动 {program} 失败：{e}')
            return False

        self._proc_lines = queue.Queue()
        self._proc_kind = kind
        self._proc_cmd = dict(cmd)
        self._proc_result = None
        try:
            timeout = float(cmd.get('timeout_s', self.default_script_timeout))
        except (TypeError, ValueError):
            timeout = self.default_script_timeout
        self._proc_deadline = time.monotonic() + max(1.0, timeout)


        self._proc_thread = threading.Thread(
            target=self._read_proc, args=(self._proc, self._proc_lines),
            daemon=True, name=f'{kind}-reader')
        self._proc_thread.start()
        self.get_logger().info(f'{kind}: 已启动 {program} {" ".join(argv)}')
        return True

    @staticmethod
    def _read_proc(proc, lines: queue.Queue) -> None:
        """后台线程：把子程序输出逐行塞进队列（不阻塞 ROS 执行器）。"""
        try:
            for line in proc.stdout:
                lines.put(line.rstrip('\n'))
        except Exception:  # noqa: BLE001 - 进程被杀时读管道会抛，忽略
            pass

    def _poll_proc(self) -> bool:
        """检查子程序是否结束。返回 True = 结束并已处理，False = 还在跑。"""
        if self._proc is None:
            self.phase = 'stepping'
            return True

        timed_out = time.monotonic() > self._proc_deadline
        if self._proc.poll() is None and not timed_out:
            return False

        if timed_out and self._proc.poll() is None:
            self.get_logger().warning(f'{self._proc_kind}: 运行超时，强制结束')
            try:
                self._proc.terminate()
                self._proc.wait(timeout=2.0)
            except Exception:  # noqa: BLE001
                try:
                    self._proc.kill()
                except Exception:  # noqa: BLE001
                    pass

        code = self._proc.poll()
        self._proc = None
        kind = self._proc_kind
        self._proc_kind = ''
        # 进程退出和读线程收完管道之间有几毫秒空档；不等它就可能漏掉
        # 最后一行 JSON（视觉结果通常在最后一行）。
        thr = self._proc_thread
        self._proc_thread = None
        if thr is not None:
            thr.join(timeout=1.0)
        self._proc_result = self._parse_proc_result()
        if (self._proc_result is None
                and kind in ('align', 'vision_pick', 'vision_put')
                and getattr(self, '_proc_tail', None)):
            # 子程序秒退（参数不认、摄像头打不开、路径错）时，以前这些输出被
            # 吞掉，界面上只剩"没返回 JSON"，看起来就是"点了运行没反应"。
            self.get_logger().warning(
                f'{kind}: 子程序没有返回 JSON（退出码 {code}），最后输出：'
                + ' | '.join(self._proc_tail))
        # 子程序（尤其 color_pick 的视觉跟随）会直接动云台，状态机的目标镜像
        # 已经对不上了。重置成 None，下一条相对指令用实测角重新起算。
        self.gimbal_target = None

        if kind == 'align':
            self._apply_align()
        elif kind == 'vision_pick':
            self._apply_vision_pick()
        elif kind == 'vision_put':
            self._apply_vision_result(self._proc_result or {}, 'vision_put')
        else:
            self._publish_state(f'程序结束（退出码 {code}）')
            self.phase = 'stepping'
        return True

    def _parse_proc_result(self):
        """从子程序的 stdout 最后一行 / result_file 里找 JSON 对象。

        约定：脚本要回传结果时，在最后一行打印一个 JSON 对象即可，例如
            print(json.dumps({"dx_m": 0.01, "dy_m": -0.02, "dyaw_deg": 1.5}))
        也可以写进 result_file，避免 stdout 混着日志不好挑。
        """
        cmd = self._proc_cmd or {}
        path = str(cmd.get('result_file', '') or '').strip()
        if path:
            try:
                with open(os.path.expanduser(os.path.expandvars(path)),
                          'r', encoding='utf-8') as f:
                    data = json.load(f)
                if isinstance(data, dict):
                    return data
            except Exception:  # noqa: BLE001 - 没有结果文件是正常情况
                pass

        lines = []
        while True:
            try:
                lines.append(self._proc_lines.get_nowait())
            except queue.Empty:
                break
        # 留最后几行给 _poll_proc 打日志：脚本没输出 JSON 时（argparse 报错、
        # 摄像头打不开）这是唯一能看出原因的线索。
        self._proc_tail = [line.strip() for line in lines if line.strip()][-5:]
        for line in reversed(lines):
            text = line.strip()
            if not text.startswith('{'):
                continue
            try:
                data = json.loads(text)
            except Exception:  # noqa: BLE001
                continue
            if isinstance(data, dict):
                return data
        return None

    def _apply_align(self):
        """视觉矫正：把结果里的 dx/dy/dyaw 叠加到当前目标位姿，并重新下发。"""
        data = self._proc_result or {}
        try:
            dx = float(data.get('dx_m', 0.0))
            dy = float(data.get('dy_m', 0.0))
            dyaw = math.radians(float(data.get('dyaw_deg', 0.0)))
        except (TypeError, ValueError):
            data = {}
            dx = dy = dyaw = 0.0

        if not data:
            self._publish_state('视觉校准没有返回 JSON，跳过（目标位姿不变）')
            self.phase = 'stepping'
            return

        self.tx += dx
        self.ty += dy
        self.tyaw += dyaw
        # 视觉校准必须把位置和朝向都修正到位。wait_yaw 是上一条指令留下的，
        # 如果上一条是中间航点(arrive_yaw=False)，这里会被误判成"不用转"。
        self.wait_yaw = True
        # 同样先平移到位、再原地修正朝向。
        self.move_yaw = self._hold_yaw()
        self._publish_pose(self.tx, self.ty, self.move_yaw)
        self.move_deadline = time.monotonic() + self.arrive_timeout_s
        self._publish_state(
            f'视觉校准：修正 dx={dx:+.3f}m dy={dy:+.3f}m '
            f'dyaw={math.degrees(dyaw):+.1f}°，重新到位')
        self.phase = 'moving'

    def _apply_vision_pick(self):
        """视觉定点抓取：把识别出的云台角度填进 pick 宏，插到当前指令后面执行。

        位姿优先级：视觉 JSON 值 → pick_default_* 兜底；yaw/lift/extend 再统一
        加 pick_*_offset（机械标定修正，不改视觉程序就能整体平移抓取点）。
        """
        if (self._proc_cmd or {}).get('no_pick'):
            # 一次性子程序模式的兼容路径（color_pick 现在走常驻视觉进程，见 _tick 'vision'）
            self._apply_vision_result(self._proc_result or {})
            return
        data = self._proc_result or {}
        gp = self.get_parameter

        def _num(key, default_key):
            return float(data.get(key, gp(default_key).value))

        pick = {'cmd': 'pick',
                'yaw_deg': _num('yaw_deg', 'pick_default_yaw_deg')
                           + float(gp('pick_yaw_offset_deg').value),
                'lift_deg': _num('lift_deg', 'pick_default_lift_deg')
                            + float(gp('pick_lift_offset_deg').value),
                'safe_lift_deg': _num('safe_lift_deg', 'pick_safe_lift_deg'),
                'extend_deg': _num('extend_deg', 'pick_default_extend_deg')
                              + float(gp('pick_extend_offset_deg').value),
                'gripper_open': float(data.get(
                    'gripper_open', gp('pick_gripper_open_deg').value)),
                'gripper_close': float(data.get(
                    'gripper_close', gp('pick_gripper_close_deg').value)),
                'settle_ms': int(data.get(
                    'settle_ms', gp('pick_settle_ms').value))}

        if not data:
            self._publish_state('视觉识别没有返回 JSON，使用默认抓取位')
        else:
            self._publish_state(
                f'视觉识别：yaw={pick.get("yaw_deg", 0)}° '
                f'lift={pick.get("lift_deg", 0)}° '
                f'ext={pick.get("extend_deg", 0)}°，开始抓取')

        expanded = self._macro_pick(pick, 'pick')
        self.commands[self.index + 1:self.index + 1] = expanded
        self.phase = 'stepping'

    def _apply_vision_result(self, data: dict, label: str = 'color_pick'):
        """视觉指令的结果：只报告 + 可选的对中后补偿，不自动抓取。

        但不能只看"有没有结果"就报成功——视觉超时/没找到物料/打不开摄像头时
        JSON 里是 ok:false，必须原样报到界面上，否则后续夹爪指令会在云台还停在
        原地的情况下"抓空"，看起来却一切正常。
        """
        if not data:
            self._publish_state(
                f'{label} 视觉程序没有返回 JSON（看程序输出：摄像头/路径/'
                'DISPLAY 问题）——继续执行后续指令')
            self.phase = 'stepping'
            return
        if not data.get('ok', True):
            # 只有 ok:true 才带 yaw/ext 角度；ok:false 时没有可信的落点，
            # 云台停在原地，后续指令照常执行（夹爪可能抓空，先看这行日志）。
            self.get_logger().warning(
                f'{label} 失败：{data.get("reason", "未知原因")}'
                f'（云台留在原地）')
            self._publish_state(
                f'{label} 失败：{data.get("reason", "未知原因")}'
                '——云台留在原地，继续执行后续指令')
            self.phase = 'stepping'
            return

        # 视觉程序是自己在速度环上动云台的，状态机的目标镜像已经对不上了。
        # 重置成 None，后面 gimbal_yaw/lift/ext 这类相对指令改用实测角重新起算。
        self.gimbal_target = None
        self.get_logger().info(
            f'{label} {data.get("color", data.get("ring", "?"))} 完成：'
            f'yaw={data.get("yaw_deg", 0):+.1f}° '
            f'lift={data.get("lift_deg", 0):+.1f}° '
            f'ext={data.get("extend_deg", 0):+.1f}°')
        self._publish_state(
            f'{label} 完成（不自动抓取）：'
            f'yaw={data.get("yaw_deg", 0):+.1f}° '
            f'lift={data.get("lift_deg", 0):+.1f}° '
            f'ext={data.get("extend_deg", 0):+.1f}°')

        # vision_put 全程走速度模式，停手后只剩"速度 0"的保持。后面紧跟着夹爪
        # 动作，把对中后的三轴角度重新下发成位置目标锁住更稳，也免得 F407 的
        # 300ms 速度超时把云台放掉。目标就是实测值，不会再多走。
        if label == 'vision_put' and 'yaw_deg' in data:
            hold = [float(data.get('yaw_deg', self.gimbal_actual[0])),
                    float(data.get('lift_deg', self.gimbal_actual[1])),
                    float(data.get('extend_deg', self.gimbal_actual[2]))]
            self._pub_gimbal.publish(Float32MultiArray(data=hold))
            self.gimbal_target = list(hold)
            self._gimbal_keepalive_deadline = self._now() + self.gimbal_keepalive_s
        # 对中后不再做 yaw/ext 补偿：需要偏移时直接把视觉跟踪的目标像素
        # （target_x / target_y，或 track_pid.json 里同名项）改到"夹爪正好
        # 到位"的位置即可，对中结果本身就是最终落点。
        self.phase = 'stepping'

    # ---------------- 统一视觉节点（/vision/command ↔ /vision/result） ----------------

    def _vision_start(self) -> bool:
        """确认统一视觉节点在线。摄像头由它常驻持有，这里不需要启动进程。"""
        if not self._vision_node_ok or self._now() - self._vision_node_t > 5.0:
            self.get_logger().warning(
                '还没收到 /vision/status（或心跳超时）：确认 vision_node 已启动')
        return True

    def _vision_stop(self, wait_s: float = 3.0):
        """取消当前视觉业务。摄像头保持打开，供下一次业务立即使用。"""
        self._vision_debug = False
        self._vision_command('stop', {})

    def _vision_command(self, action: str, args: dict) -> None:
        """给统一视觉节点发一条业务命令。

        发新业务前先丢掉上一条业务迟到的结果，避免状态机把旧结果当成这次的结果。
        """
        if action != 'stop':
            while True:
                try:
                    self._vision_node_in.get_nowait()
                except queue.Empty:
                    break
        payload = {'action': action, 'args': args or {}}
        self._pub_vision_cmd.publish(
            String(data=json.dumps(payload, ensure_ascii=False)))

    def _vision_send(self, request: dict) -> bool:
        """把内部请求转成 /vision/command。"""
        action = str(request.get('cmd') or request.get('action') or '').strip().lower()
        action = {'pick': 'color_pick', 'debug': 'track_debug'}.get(action, action)
        args = {k: v for k, v in request.items() if k not in ('cmd', 'action')}
        self._vision_command(action, args)
        return True

    def _vision_take_message(self):
        """非阻塞取一条 /vision/result；没有就返回 None。"""
        try:
            return self._vision_node_in.get_nowait()
        except queue.Empty:
            return None

    def _kill_proc(self):
        """立即结束正在跑的子程序（停止 / 超时 / 任务结束）。"""
        proc = self._proc
        self._proc = None
        self._proc_kind = ''
        self._proc_thread = None
        if proc is None:
            return
        try:
            proc.terminate()
            proc.wait(timeout=1.0)
        except Exception:  # noqa: BLE001
            try:
                proc.kill()
            except Exception:  # noqa: BLE001
                pass

    def _abort_timeout(self):
        """一条走/转/去指令超时：别让状态机永远卡住（比如车被顶住、轮子打滑）。

        把当前位置设成目标位姿，让 F407 原地锁住，然后交还控制权给手柄。
        剩下的指令不再执行——半路停下比硬着头皮跑完安全。
        """
        self._kill_proc()
        self._fix_result = None
        self.phase = 'idle'
        self.index = -1
        self.move_deadline = 0.0
        if self.odom is not None:
            self.tx, self.ty, self.tyaw = self.odom
            self._publish_pose(self.odom[0], self.odom[1], self.odom[2])
        self._pub_active.publish(Bool(data=False))
        self._publish_state(f'超时停止：{self.arrive_timeout_s:.0f}s 没到位')
        self.get_logger().warning(
            f'指令超时（>{self.arrive_timeout_s:.0f}s 未到位），已停止并交还手柄')

    # ---------------- 工具函数 ----------------

    def _arrived_xy(self) -> bool:
        """位置是否到达绝对目标 (tx, ty)。行进段只判位置，不判朝向。"""
        if self.odom is None:
            return False
        ox, oy, _ = self.odom
        dx = ox - self.tx
        dy = oy - self.ty
        return (dx * dx + dy * dy) < self.arrive_tol_xy ** 2

    def _arrived_yaw(self) -> bool:
        """车头是否转到绝对目标 tyaw。"""
        if self.odom is None:
            return False
        return abs(self._angle_diff(self.odom[2], self.tyaw)) < self.arrive_tol_yaw

    def _hold_yaw(self) -> float:
        """行进段要锁住的车头朝向 = 出发那一刻的里程计 yaw。

        还没有里程计（理论上一开始就会拦）时退回当前目标朝向。
        """
        return self.odom[2] if self.odom is not None else self.tyaw

    @staticmethod
    def _angle_diff(a: float, b: float) -> float:
        """两个角度的差，结果归一化到 (-π, π]（处理 ±180° 环绕）。"""
        return (a - b + math.pi) % (2.0 * math.pi) - math.pi

    def _publish_set_odom(self, x, y, yaw):
        """把当前位姿定义成 (x,y,yaw)（交给 f407_bridge 改偏移）。"""
        p = Pose2D()
        p.x = float(x)
        p.y = float(y)
        p.theta = float(yaw)
        self._pub_set_odom.publish(p)

    def _publish_pose(self, x, y, yaw):
        p = Pose2D()
        p.x = float(x)
        p.y = float(y)
        p.theta = float(yaw)
        self._pub_pose.publish(p)

    def _publish_state(self, text: str):
        s = String()
        s.data = text
        self._pub_state.publish(s)

    # ==================== 旋转扫描（spin_scan 指令） ====================

    def _publish_vel(self, wz, vx=0.0, vy=0.0):
        """发底盘速度。wz 单位 rad/s，正 = 逆时针（俯视）。"""
        t = Twist()
        t.linear.x = float(vx)
        t.linear.y = float(vy)
        t.angular.z = float(wz)
        self._pub_vel.publish(t)

    def _spin_start(self, cmd):
        """进入 spinning 相位：慢速恒速原地转 |deg| 度。

        不用 /cmd_pose 转，是因为位置环会把车全速甩到目标朝向（快、点云拖尾）。
        /cmd_vel 给恒速，F407 会把它积分进航向目标，停手后航向环继续按住。

        参数（上位机「动作序列」里填）：
            deg         相对转角，正 = 逆时针（左转），默认 90
            speed_dps   可选，覆盖 vehicle.yaml 的 spin_scan_speed_dps
        """
        try:
            deg_req = float(cmd.get('deg', 90.0))
        except (TypeError, ValueError):
            deg_req = 90.0
        try:
            speed = abs(float(cmd.get('speed_dps', self.spin_speed_dps)))
        except (TypeError, ValueError):
            speed = self.spin_speed_dps
        speed = min(max(speed, 5.0), 90.0)      # 太慢扫不完，太快点云拖成扇形

        prefix = f'[{self.index+1}/{len(self.commands)}] '
        if self.odom is None:
            self._publish_state(prefix + '旋转扫描需要里程计，跳过')
            self.phase = 'stepping'
            return
        if abs(deg_req) < 0.5 or speed < 1.0:
            self._publish_state(prefix + '旋转扫描角度为 0，跳过')
            self.phase = 'stepping'
            return

        self.spin_total = math.radians(deg_req)
        self.spin_sign = 1.0 if deg_req >= 0.0 else -1.0
        self.spin_rate = math.radians(speed)
        self.spin_start_yaw = self.odom[2]
        # 绝对目标航向：结束时用 POSE 下发，F407 的航向环直接以它为 0 误差点，
        # 不再受"Wz 积分目标超前"的影响。卷绕回 (-180,180]。
        self.spin_target_yaw = self._angle_diff(
            self.spin_start_yaw + self.spin_total, 0.0)
        # 提前收油量 = 跟踪滞后 ω/head_kp（当前调参页 head_kp=2.4）。参数只是
        # 上限；改过调参页的 head_kp 就按 2.4/新值 重算，或者直接调
        # spin_scan_stop_lead_deg。最多提前一半，短角度别一上来就交给 POSE。
        self.spin_lead_rad = min(math.radians(self.spin_stop_lead_deg),
                                 self.spin_rate / 2.4,
                                 abs(self.spin_total) * 0.5)
        self.spin_last_yaw = self.odom[2]
        self.spin_progress = 0.0
        # 兜底超时：正常 |deg|/speed 秒；给 3 倍 + 6s（含起步的加速段）
        self.move_deadline = (self._now()
                              + abs(deg_req) / max(speed, 1.0) * 3.0 + 6.0)
        self._publish_vel(0.0)                  # 先清掉上一次残留的速度
        self._pub_spin.publish(String(data='start'))   # 通知上位机开始攒点
        self._publish_state(
            prefix + f'旋转扫描 {deg_req:+.0f}° @ {speed:.0f}°/s'
                     f'（{"逆时针" if deg_req >= 0 else "顺时针"}，边转边扫）')
        self.phase = 'spinning'

    def _spin_finish(self, reason):
        """收工：目标位姿同步到实测、通知上位机冻结地图。"""
        # 正常路径已经在 spin_stop 发了 POSE 精确目标，这里**不能**再发 VEL：
        # VEL 帧会清掉 PosTarget.Valid，车就会停在半路。只有中止/超时才刹一帧。
        if reason:
            self._publish_vel(0.0)
        self._pub_spin.publish(String(data='done'))
        if self.odom is not None:
            # 车转过了，状态机的目标位姿必须跟上，否则下一条 move/goto 会
            # 按旧朝向算位移（表现为走歪、越走越偏）。正常完成时用 POSE 的
            # 精确目标，别用还在收敛的实测值。
            self.tx, self.ty = self.odom[0], self.odom[1]
            self.tyaw = self.odom[2] if reason else self.spin_target_yaw
        turned = (math.degrees(self.spin_total) if not reason
                  else math.degrees(self.spin_progress))
        target = math.degrees(self.spin_total)
        if reason:
            self._publish_state(
                f'旋转扫描中止（{reason}）：已转 {turned:+.1f}° / 目标 {target:+.0f}°')
            self.get_logger().warning(f'spin_scan 中止：{reason}，已转 {turned:+.1f}°')
        else:
            self._publish_state(
                f'旋转扫描完成：已转 {turned:+.1f}°（POS 精确收尾）')
        self.phase = 'stepping'

    def _finish(self):
        self._probe_finish()        # 最后一条指令的耗时也打出来
        self._kill_proc()
        # 序列结束就把摄像头放掉：常驻进程留着也不会被下一条序列复用
        # （_start 第一件事就是 _vision_stop），只会一直占着 /dev/video0，
        # 让下次 open 打不开摄像头。
        self._vision_stop()
        self.phase = 'idle'
        self._pub_active.publish(Bool(data=False))       # 交还控制权给手柄
        self._publish_state('全部完成')

    @staticmethod
    def _now() -> float:
        """当前时间（秒）。"""
        import time
        return time.monotonic()


def main(args=None):
    rclpy.init(args=args)
    node = MotionPlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
