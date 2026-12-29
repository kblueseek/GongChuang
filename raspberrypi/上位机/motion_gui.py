#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""上位机：动作序列 + 雷达地图 + 九节点动作序列 + PID 调参（四合一）。

================ 大白话：这个程序是干什么的 ================

左边四个页签：

  【动作序列】通用指令序列：编辑 move / turn / gimbal / gripper / script …
      点底部【▶ 执行】发到树莓派，motion_planner 一条一条跑。

  【雷达 / 地图】从 vision 分支的 map_app 整合进来：
      · 按 field.json 的尺寸画出场地（灰色车道、淡黄禁行块、5×5 格）；
      · 接 D6 雷达串口（或模拟雷达）扫几圈，把回波打到地图上；
      · 自动识别圆柱/未知障碍，把占住的 450mm 格标红；
      · 鼠标点地图上的任意位置 → A* 规划绕开障碍的路径（只规划，不下发）；
      · 旋转扫描（④）：车体两侧被挡、只看得见车头一个扇区时，让车原地转
        90°，边转边把每帧点云按当拍车头角放回场地系 —— 覆盖率从 50~68%
        补到 100%（视野 90°/120° 时）。几何推导和实测覆盖率见 spin_scan.py。

  【节点动作序列】整场比赛的 9 个点：每到一个点要做什么，都在这里编辑。
      点的位置来自 field.json 的 mission.route（START → 扫码 → 原料 → … → START，
      正好 9 个）。点底部【▶ 执行】后，上位机先按雷达地图逐段规划路线，
      把车开到第 1 个点，跑该点的动作；再开去第 2 个点…直到第 9 个点。
      动作不只有给 407 的指令，还能：
        · script        启动任意程序（例如视觉识别窗口、标定脚本）；
        · align         跑视觉程序并读回 JSON，用视觉结果修正小车位姿；
        · init          直接写里程计：把车当前物理位置定义成给定 odom（不靠视觉），
                        发车前在启停区清漂移；
        · calibrate     圆环工位视觉矫正：识别三圆环并把中间环对到画面基准，
                        然后把里程计写成给定值（参数 = 车体对准后应处的 odom）；
        · vision_pick   视觉识别物料后自动执行定点抓取；
        · pick / place  抓取/放置宏（云台+夹爪+延时）。

  【PID 调参】在线改小车的所有关键参数，不用重新烧录：
      · 前进/平移最大速度、转向最大角速度、单轮最大转速；
      · 位置环 PID、转向环 PID、云台位置环 PID（位置环在 407 里跑）；
      · 云台零点 / 限位 / 松轴：把云台摆到固定位后【设为零点】，限位相对零点生效；
        限位可直接改数值后【下发限位】，和树莓派状态屏示教的是同一份；
        【松轴】让电机关掉保持力，方便手拨找位置（会先整车失能）；
      · 右边波形可切换 位置环 / 转向环 / 云台环，看目标 vs 实际。

================ 底部按钮 ================

只有两个：【▶ 执行】按当前页签决定执行什么（会先重新使能整车），
          【■ 停止】立刻停车并整车失能（含正在跑的脚本/视觉子程序）。
  动作序列页：执行左边整段序列
  节点页：    执行九点任务（走完 9 个点，每个点跑自己的动作）
  雷达页：    执行当前规划好的路径
  PID 页：    把当前所有调参值重新下发一遍

其他"点一下就动车"的按钮全部取消了，避免误触。

================ 坐标怎么对上 ================

新方案：里程计 = 固定场地坐标。

    · 场地原点 = 启停区1 方块右上角；+x 向左、+y 向下；单位 mm（界面显示 m）。
    · 车在启停区1 时 odom=(0.15,0.15,0)，在启停区2 时 (0.15,2.25,0)。
    · 发车前在【雷达/地图】页选启停区、点【发车准备】；任务开头的 init 会发
      /set_odom 把 odom 写成这个固定值。陀螺仪 0 是 ROS 侧软清零（IMU 原始 yaw
      不一定为 0），只要车头朝 +x 即可。
    · 界面所有坐标（状态栏、鼠标悬停、目标点、九节点、下发 goto）都用这套固定
      场地坐标；场地几何在 field.json / mapping.py 里仍用 mm。
    · 视觉 calibrate 仍会发 /set_odom 修漂移；GUI 的 odom_start 锚点会同步，
      场地坐标保持不变。calibrate 的目标坐标要按固定场地系重新实测。

================ 运行前提 ================

1. 树莓派上先跑 scripts/run_car.sh（f407_bridge + motion_planner 都在）；
2. 雷达串口有权限（一般要把用户加进 dialout 组）；
3. 跑： bash scripts/run_gui.sh

================ 安全 ================

界面上"■ 停止（含导航）" = /motion_stop，状态机会停在原地并交还手柄控制权。
导航过程中手柄除 B（失能）外全部让位，见 joy_control 的说明。
"""

import copy
import json
import math
import re
import os
import queue
import signal
import threading
import time
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, \
    qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from car_interfaces.msg import Pose2D
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Float32MultiArray, Int32, Int32MultiArray, String

import tkinter as tk
from tkinter import filedialog, messagebox, simpledialog, ttk

import lidar_d6
import mapping
import spin_scan

HERE = os.path.dirname(os.path.abspath(__file__))
CFG_PATH = os.path.join(HERE, "field.json")
NODES_PATH = os.path.join(HERE, "nodes.json")
# PID 调参页的配置文件：滑杆改动自动保存到这里，下次开 GUI 自动恢复。
# 想还原固件默认，PID 页点【恢复默认】即可（会把默认值写回此文件）。
TUNE_PROFILE_PATH = os.path.join(HERE, "tune_profile.json")

# 视觉跟踪 PID（color_pick 用的云台速度环）：直接读写这个 JSON，不走 407 调参通道。
# vision_node 的 color_pick 业务每次开始都会读它，所以改完、下次执行 color_pick 就生效。
TRACK_PID_PATH = os.path.normpath(
    os.path.join(HERE, "..", "vision", "config", "track_pid.json"))

# 视觉对环 PID（vision_put 用的云台速度环）：另一套参数，另一份 JSON。
# vision_node 的 vision_put 业务每次开始读它，所以改完、下次执行 vision_put 就生效。
PUT_PID_PATH = os.path.normpath(
    os.path.join(HERE, "..", "vision", "config", "vision_put.json"))

# 视觉矫正参数（calibrate 用的底盘对位 PID / 滞环 / 收敛）：又一份 JSON。
# vision_node 的 calibrate 业务每次开始读它，所以改完、下次执行 calibrate 就生效。
CAL_PID_PATH = os.path.normpath(
    os.path.join(HERE, "..", "vision", "config", "calibrate.json"))

# 舵机角度（夹爪 / 载物盘）：滑杆改动自动保存，下次开 GUI 恢复。
# 直接发 /cmd_servo，由 f407_bridge 转发 F407，不经过 motion_planner。
SERVO_PROFILE_PATH = os.path.join(HERE, "servo_profile.json")

# ---------------- 配色（和 map_app 一致） ----------------
C_BG      = "#ffffff"
C_WHITE   = "#f8f8f6"
C_LANE    = "#cbcbcb"
C_CONN    = "#e2e2e2"
C_YELLOW  = "#fdf7cd"
C_BLUE    = "#1a3ceb"
C_POINT   = "#696969"
C_CYL     = "#e21e3c"
C_BLOB    = "#aa6e14"
C_PATH    = "#146ede"
C_LIDAR   = "#008c50"
C_GOAL    = "#8e24aa"

# ==================== 指令类型的"元信息" ====================
COMMAND_TYPES = {
    'move':      {'params': 'dist_m', 'hint': '前进/后退距离(米)，负=后退'},
    'strafe':    {'params': 'dist_m', 'hint': '横向平移(米)，正=左'},
    'turn':      {'params': 'deg', 'hint': '转向角(度)，正=左转(逆时针)，负=右转'},
    'goto':      {'params': 'x_m,y_m,yaw_deg', 'hint': '绝对位姿(固定场地系)：x(米), y(米), 朝向(度)'},
    'gimbal':    {'params': 'yaw_deg,lift_deg,extend_deg', 'hint': '云台三轴绝对角(度)，逗号分隔'},
    'gimbal_yaw':  {'params': 'delta_deg[,tol_deg[,timeout_ms]]',
                    'hint': '云台 yaw 相对微调(度)：在当前角度上加减，只动 yaw 轴。'
                            '会自动等到位再走下一条，后面不用加 delay。'
                            '可省略后两个参数（默认容差 2°、超时 2500ms）'},
    'gimbal_lift': {'params': 'delta_deg[,tol_deg[,timeout_ms]]',
                    'hint': '云台 lift 相对微调(度)：在当前角度上加减，只动 lift 轴。'
                            '例：-20 = 再降 20°，用来从"物料居中"降到"抓取高度"。'
                            '自动等到位再走下一条'},
    'gimbal_ext':  {'params': 'delta_deg[,tol_deg[,timeout_ms]]',
                    'hint': '云台 extend 相对微调(度)：在当前角度上加减，只动 extend 轴。'
                            '自动等到位再走下一条'},
    'gripper':   {'params': 'deg', 'hint': '夹爪角度(0~180)'},
    'plate':     {'params': 'deg', 'hint': '载物盘角度(0~180)'},
    'cam':       {'params': 'deg', 'hint': '相机角度(0~180)'},
    'enable':    {'params': 'en', 'hint': 'true=使能 / false=失能'},
    'delay':     {'params': 'ms', 'hint': '原地等待毫秒数'},
    'init':      {'params': 'x_m,y_m[,yaw_deg]',
                 'hint': '把当前物理位姿写成固定场地坐标（发 /set_odom）：'
                 '执行瞬间车所在的物理位置 = 这里填的 (米, 米, 度)。发车时写 '
                 '(0.15,0.15,0) 或 (0.15,2.25,0)，之后 odom 直接当场地坐标用。'
                 'yaw_deg 可省略 = 保持当前航向。执行时会等 /odom 变成目标值再走下一条。'},
    'calibrate': {'params': 'x_m,y_m[,yaw_deg]',
                 'hint': '圆环工位视觉矫正：填入"车体对准后应该处在的固定场地坐标"(米)，'
                 '例：2.0,1.0。由 vision_node 的 calibrate 业务用共享摄像头识别三个圆环，'
                 '小步动车把中间环对到画面标定基准，然后把这个 odom 坐标写进 /set_odom，'
                 '清除累计误差。第三个参数 yaw_deg 可选：填了就把校准后车体航向(度)一并写入 '
                 'odom；不填则沿用 calibrate.json 的 align_yaw_deg（通常为空 = 只修位置、'
                 '不动航向）。失败/超时会跳过这一条。'
                 '不要再同时跑旧的 vision/main.py（会抢摄像头）'},
    'comment':   {'params': 'text', 'hint': '注释文本(可含逗号)'},

    # ---- 复杂动作（motion_planner 里实现）----
    'script': {
        'params': 'program|args|cwd|wait|timeout_s',
        'hint': '启动一个程序。用竖线分隔：程序|参数|工作目录|等结束1/0|超时秒。'
                '例：python3|/home/pi/vision/main.py --device /dev/video0|/home/pi/vision|0|120'
    },
    'align': {
        'params': 'program|args|cwd|timeout_s|result_file',
        'hint': '视觉矫正小车位姿。程序最后一行打印 JSON：'
                '{"dx_m":0.01,"dy_m":-0.02,"dyaw_deg":1.5}；也可写进 result_file。'
    },
    'vision_pick': {
        'params': 'program|args|cwd|timeout_s',
        'hint': '视觉识别物品后抓取。程序打印 JSON：'
                '{"yaw_deg":0,"lift_deg":-40,"extend_deg":150}，缺省用默认抓取位。'
    },
    'pick': {
        'params': 'yaw_deg,lift_deg,safe_lift_deg,extend_deg,gripper_open,gripper_close,settle_ms',
        'hint': '抓取宏：张爪→到安全位→下降到抓取位→夹紧→抬起。'
                '例：0,-40,0,150,120,35,800'
    },
    'place': {
        'params': 'yaw_deg,lift_deg,extend_deg[,gripper_open'
                  '[,gripper_close[,settle_ms]]]',
        'hint': '放置宏：直接到放置位→张爪；不再经过安全高度，也不再自动抬回。'
                '需要抬起/收回就在后面紧跟 gimbal_lift。例：0,-40,150,120,35,800'
    },
    # ---- 任务码驱动动作（参数可写任务码占位符 $b1c1$/$b1p1$/$b2c1$/$b2p1$…）----
    'color_pick': {
        'params': 'color',
        'hint': '云台跟随到指定颜色物料上方，只跟随不抓取（阻塞，等到位才走下一句）。'
                'color=1~6 或占位符，例：$b1c1$；也可写 open / close：'
                'open=确认 vision_node 在线（摄像头常开，不阻塞），close=停止当前视觉业务'
                '（摄像头不关）。动作由 vision_node 的 color_pick 业务执行。'
    },
    'track_debug': {
        'params': 'color',
        'hint': '纯调参：一直跟随该颜色（1~6），不判“对中完成”；到 PID 页拖滑块，'
                '1 秒内生效，点■停止结束。可写第 2 个参数覆盖超时秒数（默认 600）'
    },
    'vision_put': {
        'params': 'ring,target_x,target_y',
        'hint': '盲放到大概位置之后的视觉对环（阻塞约 4~6s，由 vision_node 的 vision_put 业务执行）：'
                '用圆环检测找到环心，'
                '把环心推到画面固定像素——摄像头和夹爪相对位置固定，'
                '"环心落到目标像素"就等于"夹爪正对环心"，不需要识别物料。'
                'ring=0 取离目标像素最近的环（1~3 可指定左/中/右）；'
                'target_x/target_y 留空 = 用「视觉对环 PID」页存的目标像素'
                '（vision_put.json，当前默认 659/520），写了则只覆盖这一条动作。'
                '例：0,659,520'
    },
    'number_put': {
        'params': 'number',
        'hint': '放到指定编号圆环（1/2/3 从左到右，不识别、按几何解算）。'
                '前面必须先有 calibrate 对位。可写占位符 $b1p1$'
    },
    'double_put': {
        'params': 'yaw_deg,lift_deg,extend_deg[,use_last'
                  '[,offset_yaw[,offset_lift[,offset_ext]]]]',
        'hint': '叠放/暂存区放置。写三轴时按输入位姿放：use_last=1 优先用 '
                'vision_put 记录的同工位最终位姿（不用再调），再减三轴偏移；'
                'use_last=0 只用输入值。例：15.5,1450,600,1,0,0,0。'
                '显式三轴模式不再自动加 stack_lift_deg，叠层高度直接写进 '
                'lift_deg（或用负的 offset_lift 抬高）。'
                '只写一个环号（如 $b2p1$）时保持旧的按环号查表模式。'
    },
    'place_tray': {
        'params': 'yaw_deg,lift_deg,extend_deg[,retract_deg[,lead_s]]',
        'hint': '放到载物盘（阻塞）：yaw/lift 开始转的同时把 ext 收到 '
                'place_tray_retract_extend_deg（ext 调得快就几百毫秒收完，转动全程'
                '力臂短、带料不抖），yaw 预计还剩 lead_s 秒就把 ext 伸出去，两个'
                '动作叠着跑。按秒不按度：yaw 跑满时 50° 只有 40ms，写死角度等于'
                '没提前。retract/lead_s 不填就用 vehicle.yaml 的参数（0 = 等 yaw'
                '完全到位再伸）。抓完料停在哪都能用。例：650,-980,248'
    },
    'tray_slot': {
        'params': 'number',
        'hint': '载物盘转到第 N 个料位（1~3）。角度在 vehicle.yaml 的 tray_slotN_deg 实测填写'
    },
    'spin_scan': {
        'params': 'deg[,speed_dps]',
        'speed': True,          # 编辑器里额外给一个「转速」输入框
        'hint': '旋转扫描：原地慢速转 deg 度（正=逆时针/左转，负=顺时针/右转），'
                '边转边让雷达攒点云，转完自动停、地图冻结。'
                '转速填右边的框；留空 = vehicle.yaml 的 spin_scan_speed_dps（30°/s）。'
                '建议 15~45：越快越省时间，但 3m 外点云会拖成扇形（60°/s 时约 65mm）。'
                '⚠ 车体两侧被挡住只能看车头一个扇区时用它补盲：'
                '从启停区1 看全场张角约 118°，30°/s×3s=90° 就够。'
                '⚠ 车必须先 enable，且原地转的外接圆要留够（300mm 车体 ≈ 212mm）'
    },
}


def cmd_to_text(cmd: dict) -> str:
    """把一条指令字典，变成列表里给人看的一句话。"""
    name = cmd.get('cmd')
    if name == 'move':
        return f"前进 {cmd.get('dist_m', 0):+.2f} 米"
    if name == 'strafe':
        return f"横移 {cmd.get('dist_m', 0):+.2f} 米"
    if name == 'turn':
        return f"转向 {cmd.get('deg', 0):+.0f}°"
    if name == 'goto':
        return (f"去 ({cmd.get('x_m', 0):+.3f}, {cmd.get('y_m', 0):+.3f})m "
                f"朝向 {cmd.get('yaw_deg', 0):+.1f}°")
    if name == 'gimbal':
        return f"云台 yaw={cmd.get('yaw_deg', 0)}° lift={cmd.get('lift_deg', 0)}° ext={cmd.get('extend_deg', 0)}°"
    if name in ('gimbal_yaw', 'gimbal_lift', 'gimbal_ext'):
        axis = {'gimbal_yaw': 'yaw', 'gimbal_lift': 'lift',
                'gimbal_ext': 'ext'}[name]
        text = f"云台 {axis} {float(cmd.get('delta_deg', 0) or 0):+.1f}°（相对，等到位）"
        if 'tol_deg' in cmd:
            text += f" ±{cmd['tol_deg']}°"
        return text
    if name == 'gripper':
        return f"夹爪 {cmd.get('deg', 0)}°"
    if name == 'plate':
        return f"载物盘 {cmd.get('deg', 0)}°"
    if name == 'cam':
        return f"相机 {cmd.get('deg', 0)}°"
    if name == 'enable':
        return f"使能 {'开' if cmd.get('en', True) else '关'}"
    if name == 'delay':
        return f"等待 {cmd.get('ms', 0)} ms"
    if name == 'init':
        text = (f"里程计初始化 → odom=({cmd.get('x_m', 0):+.3f}, "
                f"{cmd.get('y_m', 0):+.3f})m")
        if cmd.get('yaw_deg') not in (None, ''):
            text += f" {float(cmd['yaw_deg']):+.1f}°"
        else:
            text += " 保持航向"
        return text
    if name == 'calibrate':
        if 'x_m' in cmd or 'y_m' in cmd:
            text = (f"视觉矫正 车体odom=({cmd.get('x_m', 0):+.3f}, "
                    f"{cmd.get('y_m', 0):+.3f})m")
            if cmd.get('yaw_deg') not in (None, ''):
                text += f" 航向={float(cmd['yaw_deg']):+.1f}°"
            return text
        return "视觉矫正（未填目标坐标）"
    if name == 'comment':
        return f"// {cmd.get('text', '')}"
    if name == 'script':
        prog = cmd.get('program', '')
        args = cmd.get('args', '')
        wait = '等结束' if cmd.get('wait', True) else '后台'
        return f"启动程序 {prog} {args}".strip() + f"（{wait}）"
    if name == 'align':
        return f"视觉矫正位姿 ← {cmd.get('program', '')} {cmd.get('args', '')}".strip()
    if name == 'vision_pick':
        return f"视觉识别并抓取 ← {cmd.get('program', '')} {cmd.get('args', '')}".strip()
    if name in ('pick', 'place'):
        verb = '抓取' if name == 'pick' else '放置'
        return (f"{verb} yaw={cmd.get('yaw_deg', 0)}° lift={cmd.get('lift_deg', 0)}° "
                f"ext={cmd.get('extend_deg', 0)}° 夹爪{cmd.get('gripper_close', 35)}°")
    if name == 'vision_put':
        ring = cmd.get('ring', 0)
        tx, ty = cmd.get('target_x'), cmd.get('target_y')
        where = ('PID 页默认像素' if tx in (None, '') and ty in (None, '')
                 else f'像素({tx or "?"},{ty or "?"})')
        return f"视觉对环 环={ring if ring not in (None, '') else '最近'} → {where}"
    if name == 'color_pick':
        color = str(cmd.get('color', '?')).strip().lower()
        if color == 'open':
            return '确认视觉节点在线（摄像头常开，不阻塞）'
        if color == 'close':
            return '停止当前视觉业务（摄像头不关）'
        return f"云台跟随物料 颜色={cmd.get('color', '?')}"
    if name == 'track_debug':
        text = f"跟踪调试 颜色={cmd.get('color', '?')}（一直跟，■停止）"
        if 'timeout_s' in cmd:
            text += f" 最长 {cmd['timeout_s']:.0f}s"
        return text
    if name == 'number_put':
        return f"放到圆环 {cmd.get('number', '?')}"
    if name == 'double_put':
        if any(k in cmd for k in ('yaw_deg', 'lift_deg', 'extend_deg')):
            text = (f"叠放 yaw={cmd.get('yaw_deg', 0)}° "
                    f"lift={cmd.get('lift_deg', 0)}° "
                    f"ext={cmd.get('extend_deg', 0)}°")
            if int(float(cmd.get('use_last', 0) or 0)):
                text += '，用上次视觉闭环'
            offs = (cmd.get('offset_yaw_deg', 0), cmd.get('offset_lift_deg', 0),
                    cmd.get('offset_extend_deg', 0))
            if any(float(v or 0) for v in offs):
                text += (f"，偏移({float(offs[0] or 0):+g},"
                         f"{float(offs[1] or 0):+g},"
                         f"{float(offs[2] or 0):+g})")
            return text
        return f"叠放到圆环 {cmd.get('number', '?')}"
    if name == 'place_tray':
        text = (f"放到载物盘 yaw={cmd.get('yaw_deg', 0)}° "
                f"lift={cmd.get('lift_deg', 0)}° ext={cmd.get('extend_deg', 0)}°"
                "（转的同时收 ext，yaw 快到位时伸出）")
        if 'retract_deg' in cmd:
            text += f" 收至 {cmd['retract_deg']}°"
        if 'lead_s' in cmd:
            try:
                lead_s = float(cmd['lead_s'])
            except (TypeError, ValueError):
                text += f" 提前 {cmd['lead_s']}s"
            else:
                text += (' 不提前伸出' if lead_s == 0
                         else f" yaw 剩 {lead_s:g}s 时伸")
        elif 'lead_deg' in cmd:
            try:
                lead = float(cmd['lead_deg'])
            except (TypeError, ValueError):
                text += f" 提前 {cmd['lead_deg']}°"
            else:
                text += (' 不提前伸出' if lead == 0 else f" 提前 {lead:g}°")
        return text
    if name == 'tray_slot':
        return f"载物盘转到料位 {cmd.get('number', '?')}"
    if name == 'spin_scan':
        text = f"旋转扫描 {float(cmd.get('deg', 0) or 0):+.0f}°"
        if cmd.get('speed_dps') is not None:
            text += f" @ {float(cmd['speed_dps']):.0f}°/s"
        return text + "（边转边扫）"
    return str(cmd)


def build_cmd(name: str, params_str: str) -> dict:
    """根据指令类型 + 用户填的参数串，生成一条指令字典。"""
    if name == 'comment':
        return {'cmd': name, 'text': params_str.strip()}
    parts = [p.strip() for p in params_str.split(',') if p.strip() != '']

    if name in ('move', 'strafe'):
        return {'cmd': name, 'dist_m': float(parts[0]) if parts else 0.0}
    if name == 'turn':
        return {'cmd': name, 'deg': float(parts[0]) if parts else 0.0}
    if name == 'goto':
        vals = [float(p) for p in parts] + [0.0, 0.0, 0.0]
        return {'cmd': name, 'x_m': vals[0], 'y_m': vals[1], 'yaw_deg': vals[2]}
    if name == 'gimbal':
        vals = [float(p) for p in parts] + [0.0, 0.0, 0.0]
        return {'cmd': name, 'yaw_deg': vals[0], 'lift_deg': vals[1], 'extend_deg': vals[2]}
    if name in ('gimbal_yaw', 'gimbal_lift', 'gimbal_ext'):
        # 相对量：只存一个增量，执行时加到云台当前角度上。
        # 可选第 2/3 个参数覆盖"到位"容差和超时；不填就交给 motion_planner
        # 的 gimbal_arrive_tol_deg / gimbal_arrive_timeout_s。
        cmd = {'cmd': name, 'delta_deg': float(parts[0]) if parts else 0.0}
        if len(parts) > 1:
            cmd['tol_deg'] = float(parts[1])
        if len(parts) > 2:
            cmd['timeout_ms'] = int(float(parts[2]))
        return cmd
    if name in ('gripper', 'plate', 'cam'):
        return {'cmd': name, 'deg': float(parts[0]) if parts else 0.0}
    if name == 'enable':
        en = (parts[0].lower() in ('1', 'true', '开', 'on')) if parts else True
        return {'cmd': name, 'en': en}
    if name == 'delay':
        return {'cmd': name, 'ms': int(float(parts[0])) if parts else 0}
    if name == 'init':
        vals = [float(p) for p in parts] + [0.0, 0.0]
        cmd = {'cmd': name, 'x_m': vals[0], 'y_m': vals[1]}
        if len(parts) > 2:
            cmd['yaw_deg'] = float(parts[2])
        return cmd
    if name == 'calibrate':
        vals = [float(p) for p in parts] + [0.0, 0.0]
        cmd = {'cmd': name, 'x_m': vals[0], 'y_m': vals[1]}
        # 第三个参数是可选的 yaw：填了就随校准一起写进 odom，不填只修位置。
        if len(parts) > 2:
            cmd['yaw_deg'] = float(parts[2])
        return cmd

    # ---- 复杂动作都用竖线分隔，避免参数里带逗号（比如脚本参数） ----
    if name in ('script', 'align', 'vision_pick'):
        vals = [p.strip() for p in params_str.split('|')]
        vals += [''] * (5 - len(vals))
        cmd = {'cmd': name, 'program': vals[0], 'args': vals[1], 'cwd': vals[2]}
        if name == 'script':
            cmd['wait'] = (vals[3].lower() not in ('0', 'false', '否', 'n', 'no'))
            try:
                cmd['timeout_s'] = float(vals[4]) if vals[4] else 60.0
            except ValueError:
                cmd['timeout_s'] = 60.0
        elif name == 'align':
            try:
                cmd['timeout_s'] = float(vals[3]) if vals[3] else 60.0
            except ValueError:
                cmd['timeout_s'] = 60.0
            cmd['result_file'] = vals[4]
        else:
            try:
                cmd['timeout_s'] = float(vals[3]) if vals[3] else 60.0
            except ValueError:
                cmd['timeout_s'] = 60.0
        return cmd

    if name == 'vision_put':
        # ring,target_x,target_y —— 后两个可以留空（=画面中心）
        cmd = {'cmd': name}
        try:
            cmd['ring'] = int(float(parts[0])) if parts else 0
        except ValueError:
            cmd['ring'] = 0
        if len(parts) > 1:
            cmd['target_x'] = float(parts[1])
        if len(parts) > 2:
            cmd['target_y'] = float(parts[2])
        return cmd

    if name == 'double_put' and len(parts) >= 2:
        # 显式三轴模式（暂存区）：yaw,lift,ext[,use_last[,off_yaw[,off_lift[,off_ext]]]]
        keys = ('yaw_deg', 'lift_deg', 'extend_deg', 'use_last',
                'offset_yaw_deg', 'offset_lift_deg', 'offset_extend_deg')
        cmd = {'cmd': name}
        for key, value in zip(keys, parts):
            try:
                cmd[key] = int(float(value)) if key == 'use_last' else float(value)
            except ValueError:
                continue
        return cmd

    if name in ('color_pick', 'number_put', 'double_put'):
        # 参数可以是数字，也可以是 $b1c1$ 这类占位符（原样存，不动 motion_planner 执行时替换）
        key = 'color' if name == 'color_pick' else 'number'
        return {'cmd': name, key: parts[0] if parts else ''}

    if name == 'track_debug':
        # 参数：颜色（1~6 / 占位符），可选第 2 个 = 最长跟随秒数
        cmd = {'cmd': name, 'color': parts[0] if parts else ''}
        if len(parts) > 1:
            try:
                cmd['timeout_s'] = float(parts[1])
            except ValueError:
                pass
        return cmd

    if name == 'place_tray':
        # yaw,lift,extend[,retract[,lead_s]]；retract / lead_s 不填就用
        # vehicle.yaml 的参数（lead_s=0 表示等 yaw 完全到位再伸 ext）。
        # 允许 $b1p1$ 这类占位符：原样存，motion_planner 展开时再解析。
        cmd = {'cmd': name}
        optional = ('retract_deg', 'lead_s')
        for i, key in enumerate(('yaw_deg', 'lift_deg', 'extend_deg',
                                 'retract_deg', 'lead_s')):
            if i >= len(parts):
                if key not in optional:
                    cmd[key] = 0.0
                continue
            try:
                cmd[key] = float(parts[i])
            except ValueError:
                cmd[key] = parts[i]
        return cmd

    if name == 'tray_slot':
        return {'cmd': name, 'number': parts[0] if parts else ''}

    if name == 'spin_scan':
        # deg 正=逆时针（和 turn 同一个约定）；speed_dps 可选，覆盖
        # vehicle.yaml 的 spin_scan_speed_dps。
        cmd = {'cmd': name, 'deg': float(parts[0]) if parts else 90.0}
        if len(parts) > 1:
            try:
                cmd['speed_dps'] = float(parts[1])
            except ValueError:
                pass
        return cmd

    if name == 'pick':
        vals = [float(p) for p in parts] + [0.0] * 7
        return {'cmd': name,
                'yaw_deg': vals[0],
                'lift_deg': vals[1],
                'safe_lift_deg': vals[2],
                'extend_deg': vals[3],
                'gripper_open': vals[4] if len(parts) > 4 else 120.0,
                'gripper_close': vals[5] if len(parts) > 5 else 35.0,
                'settle_ms': int(vals[6]) if len(parts) > 6 else 800}

    if name == 'place':
        # place 不再有 safe_lift_deg：第 3 个参数直接是 extend。
        vals = [float(p) for p in parts] + [0.0] * 6
        return {'cmd': name,
                'yaw_deg': vals[0],
                'lift_deg': vals[1],
                'extend_deg': vals[2],
                'gripper_open': vals[3] if len(parts) > 3 else 120.0,
                'gripper_close': vals[4] if len(parts) > 4 else 35.0,
                'settle_ms': int(vals[5]) if len(parts) > 5 else 800}

    return {'cmd': name}


def wrap_deg(a: float) -> float:
    """角度归一化到 (-180, 180]。"""
    return (a + 180.0) % 360.0 - 180.0


# ==================== 在线调参项 ====================
# (参数编号, 键名, 显示名, 最小, 最大, 步长, 默认值, 是否整数)
# 编号必须和 F407 的 PiComm.h / pi_comm.py 一致。
TUNE_PARAMS = [
    (0x01, 'max_vx',    '前进最大速度 (m/s)',    0.0, 3.0, 0.01, 1.5, False),
    (0x02, 'max_vy',    '平移最大速度 (m/s)',    0.0, 3.0, 0.01, 1.0, False),
    (0x03, 'max_wz',    '转向最大角速度 (rad/s)', 0.0, 8.0, 0.05, 2.65, False),
    (0x04, 'max_rpm',   '单轮最大转速 (RPM)',    0,   600, 5,    400, True),
    (0x05, 'pos_kp',    '位置环 Kp',             0.0,  8.0, 0.01, 1.74, False),
    (0x06, 'pos_ki',    '位置环 Ki',             0.0,  5.0, 0.01, 0.0, False),
    (0x07, 'pos_kd',    '位置环 Kd',             0.0,  5.0, 0.01, 0.0, False),
    (0x08, 'head_kp',   '转向环 Kp',             0.0, 20.0, 0.05, 2.15, False),
    (0x09, 'head_ki',   '转向环 Ki',             0.0, 10.0, 0.01, 0.01, False),
    (0x0A, 'head_kd',   '转向环 Kd',             0.0, 10.0, 0.01, 0.0, False),
    (0x0B, 'gim_yaw_kp',  '云台yaw环 Kp',         0.0, 100.0, 0.5, 10.0, False),
    (0x0C, 'gim_yaw_ki',  '云台yaw环 Ki',         0.0, 20.0, 0.05, 0.0, False),
    (0x0D, 'gim_yaw_kd',  '云台yaw环 Kd',         0.0, 10.0, 0.05, 0.35, False),
    (0x0E, 'gim_lift_kp', '云台lift环 Kp',        0.0, 100.0, 0.5, 8.5, False),
    (0x0F, 'gim_lift_ki', '云台lift环 Ki',        0.0, 20.0, 0.05, 0.0, False),
    (0x10, 'gim_lift_kd', '云台lift环 Kd',        0.0, 10.0, 0.05, 0.2, False),
    (0x11, 'gim_ext_kp',  '云台extend环 Kp',      0.0, 100.0, 0.5, 11.5, False),
    (0x12, 'gim_ext_ki',  '云台extend环 Ki',      0.0, 20.0, 0.05, 0.0, False),
    (0x13, 'gim_ext_kd',  '云台extend环 Kd',      0.0, 10.0, 0.05, 0.15, False),
    (0x14, 'gim_yaw_speed',  '云台yaw最大速度 °/s',   0.0, 2000.0, 5.0, 1615.0, False),
    (0x15, 'gim_lift_speed', '云台lift最大速度 °/s',  0.0, 2000.0, 5.0, 1545.0, False),
    (0x16, 'gim_ext_speed',  '云台extend最大速度 °/s', 0.0, 2000.0, 5.0, 1485.0, False),
]

TUNE_GROUPS = [
    ('车速 / 限幅', ('max_vx', 'max_vy', 'max_wz', 'max_rpm')),
    ('位置环 PID', ('pos_kp', 'pos_ki', 'pos_kd')),
    ('转向环 PID', ('head_kp', 'head_ki', 'head_kd')),
    ('云台yaw环 PID', ('gim_yaw_kp', 'gim_yaw_ki', 'gim_yaw_kd')),
    ('云台lift环 PID', ('gim_lift_kp', 'gim_lift_ki', 'gim_lift_kd')),
    ('云台extend环 PID', ('gim_ext_kp', 'gim_ext_ki', 'gim_ext_kd')),
    ('云台最大速度 °/s', ('gim_yaw_speed', 'gim_lift_speed', 'gim_ext_speed')),
]

# 视觉跟踪 PID（gimbal_track_pick.py 的速度环，存 vision/config/track_pid.json）
# (键名, 显示名, 最小, 最大, 步长, 默认值, 是否整数)
TRACK_PARAMS = [
    ('kp_yaw',           '跟踪yaw Kp (px→°/s)',    0.0,  5.0, 0.01, 0.2, False),
    ('ki_yaw',           '跟踪yaw Ki',             0.0,  2.0, 0.005, 0.0, False),
    ('kd_yaw',           '跟踪yaw Kd',             0.0,  2.0, 0.005, 0.0, False),
    ('kp_extend',        '跟踪extend Kp (px→°/s)', 0.0, 10.0, 0.01, 0.8, False),
    ('ki_extend',        '跟踪extend Ki',          0.0,  2.0, 0.005, 0.0, False),
    ('kd_extend',        '跟踪extend Kd',          0.0,  2.0, 0.005, 0.0, False),
    # 固件速度模式（/cmd_gimbal_vel）不做任何限幅，这里就是跟踪的实际上限。
    # 滑杆上限和调参页"云台最大速度"（0x14~0x16 的 2000）对齐，别在这里先卡死。
    ('max_yaw_deg_s',    'yaw速度限幅 °/s',        10.0, 2000.0, 5.0, 120.0, False),
    ('max_extend_deg_s', 'extend速度限幅 °/s',     10.0, 2000.0, 5.0, 300.0, False),
    ('deadband_px',      '死区 (px)',              0.0, 100.0, 1.0, 10.0, False),
    ('deriv_tau',        '微分低通 τ (s)',         0.0,  0.5, 0.01, 0.05, False),
    # 跟随目标像素：物料最后要停在哪。设成"夹爪降下去正好夹住物料"时物料所在的
    # 像素，收工就是能直接夹的位置（对中后不再做角度补偿）。
    ('target_x',         '目标像素 X',              0.0, 1280.0, 1.0, 640.0, False),
    ('target_y',         '目标像素 Y',              0.0,  720.0, 1.0, 360.0, False),
    ('cam_rotation',     '摄像头旋转 °',           0,   270, 90,  180, True),
    ('yaw_sign',         'yaw 方向 (+1/-1)',       -1.0, 1.0, 2.0, 1.0, True),
    ('ext_sign',         'extend 方向 (+1/-1)',    -1.0, 1.0, 2.0, 1.0, True),
]

TRACK_GROUPS = [
    ('跟踪 yaw 环', ('kp_yaw', 'ki_yaw', 'kd_yaw')),
    ('跟踪 extend 环', ('kp_extend', 'ki_extend', 'kd_extend')),
    ('跟踪限幅 / 死区', ('max_yaw_deg_s', 'max_extend_deg_s', 'deadband_px', 'deriv_tau')),
    # 物料停在能夹的位置：对中后不再补 yaw/ext，偏移直接体现在目标像素上。
    ('跟随目标像素（夹爪能夹住物料时物料所在位置）', ('target_x', 'target_y')),
    ('摄像头 / 方向', ('cam_rotation', 'yaw_sign', 'ext_sign')),
]

# 视觉对环 PID（vision_put_align.py 的速度环，存 vision/config/vision_put.json）。
# 和上面的物料跟踪环是**两套独立参数**：同一个相机/云台，但任务不同——跟踪环是
# "跟着物料跑"，对环环是"把环心推到固定像素后停住"。默认值照抄已经在用的
# track_pid.json，方向和限幅也一致，所以第一次跑不用重标。
PUT_PARAMS = [
    ('kp_yaw',           '对环yaw Kp (px→°/s)',    0.0,  5.0, 0.01, 1.0, False),
    ('ki_yaw',           '对环yaw Ki',             0.0,  2.0, 0.005, 0.01, False),
    ('kd_yaw',           '对环yaw Kd',             0.0,  2.0, 0.005, 0.02, False),
    ('kp_extend',        '对环extend Kp (px→°/s)', 0.0, 10.0, 0.01, 4.99, False),
    ('ki_extend',        '对环extend Ki',          0.0,  2.0, 0.005, 0.01, False),
    ('kd_extend',        '对环extend Kd',          0.0,  2.0, 0.005, 0.015, False),
    ('max_yaw_deg_s',    'yaw速度限幅 °/s',        10.0, 2000.0, 5.0, 780.0, False),
    ('max_extend_deg_s', 'extend速度限幅 °/s',     10.0, 2000.0, 5.0, 1155.0, False),
    ('deadband_px',      '控制死区 (px)',          0.0, 100.0, 1.0, 2.0, False),
    ('deriv_tau',        '微分低通 τ (s)',         0.0,  0.5, 0.01, 0.05, False),
    # 视觉误差一阶低通：越大圆心抖动传进云台越少，但滞后越大（约等于 τ）。
    # 换环/丢环重捕时 vision_put 会自动重置滤波器。
    ('filter_tau',       '视觉低通 τ (s)',         0.0,  0.5, 0.01, 0.15, False),
    ('tol_px',           '判定对环成功 (px)',      0.0, 100.0, 1.0, 4.0, False),
    ('stable',           '连续成功帧数',            1,   30,  1,  10, True),
    # 选定最近的那个环后只跟它：新观测离上次环心超过这个像素数就当作
    # 该环丢失（原地等），不会切到旁边别的环导致云台乱晃。
    ('lock_radius_px',   '锁定环最大偏移 (px)',    20.0, 400.0, 5.0, 150.0, False),
    ('max_target_distance_px', '目标环最大偏离 (px)', 50.0, 800.0, 10.0, 300.0, False),
    # 中间区域：左右/上下分别裁掉多少比例；高度不跟着宽度等比例裁。
    # 默认左右各 0.175 = 中间 65% 宽，上下 0 = 整幅高。
    ('roi_left_crop',    '左侧裁掉比例',            0.0, 1.0, 0.05, 0.175, False),
    ('roi_right_crop',   '右侧裁掉比例',            0.0, 1.0, 0.05, 0.175, False),
    ('roi_top_crop',     '顶部裁掉比例',            0.0, 1.0, 0.05, 0.0, False),
    ('roi_bottom_crop',  '底部裁掉比例',            0.0, 1.0, 0.05, 0.0, False),
    ('yaw_sign',         'yaw 方向 (+1/-1)',       -1.0, 1.0, 2.0, -1.0, True),
    ('ext_sign',         'extend 方向 (+1/-1)',    -1.0, 1.0, 2.0, -1.0, True),
    # 夹爪正对环心时，环心落在画面的哪个像素。现场按实物摆正后读出来填这里。
    ('target_x',         '目标像素 X',             0.0, 1280.0, 1.0, 640.0, False),
    ('target_y',         '目标像素 Y',             0.0,  720.0, 1.0, 360.0, False),
    # 角度多久不变就算"臂已到位"。不能设太大：视觉一开始发速度就会顶掉位置保持。
    ('settle_stable_s',  '到位确认 (s)',           0.0,  2.0, 0.05, 0.2, False),
]

PUT_GROUPS = [
    ('对环 yaw 环', ('kp_yaw', 'ki_yaw', 'kd_yaw')),
    ('对环 extend 环', ('kp_extend', 'ki_extend', 'kd_extend')),
    ('速度限幅 / 死区 / 滤波', ('max_yaw_deg_s', 'max_extend_deg_s',
                              'deadband_px', 'deriv_tau', 'filter_tau')),
    ('判定成功', ('tol_px', 'stable')),
    ('搜索范围 / 锁环', ('lock_radius_px', 'max_target_distance_px')),
    ('中间区域（裁掉左右/上下）', ('roi_left_crop', 'roi_right_crop',
                                  'roi_top_crop', 'roi_bottom_crop')),
    ('目标像素（夹爪正对环心时环心所在位置）', ('target_x', 'target_y')),
    ('方向 / 到位确认', ('yaw_sign', 'ext_sign', 'settle_stable_s')),
]

# 视觉矫正参数（vision_node 的 calibrate 业务，存 vision/config/calibrate.json）。
# 和上面两套云台速度环不同：这里控制的是底盘 /cmd_pose，单位是 mm、mm、度。
# (键名, 显示名, 最小, 最大, 步长, 默认值, 是否整数)
CAL_PARAMS = [
    ('ctrl_kp_xy',           '对位 xy Kp (mm/s per mm)', 0.0,  5.0, 0.01, 1.0, False),
    ('ctrl_ki_xy',           '对位 xy Ki',               0.0,  2.0, 0.005, 0.02, False),
    ('ctrl_kd_xy',           '对位 xy Kd',               0.0,  2.0, 0.005, 0.15, False),
    ('ctrl_kp_yaw',          '对位 yaw Kp (°/s per °)',  0.0,  5.0, 0.01, 1.0, False),
    ('ctrl_ki_yaw',          '对位 yaw Ki',              0.0,  2.0, 0.005, 0.0, False),
    ('ctrl_kd_yaw',          '对位 yaw Kd',              0.0,  2.0, 0.005, 0.15, False),
    ('max_xy_speed_m_s',     '平移速度上限 m/s',          0.005, 0.3, 0.005, 0.06, False),
    ('max_yaw_speed_deg_s',  '转向速度上限 °/s',          1.0,  60.0, 1.0, 15.0, False),
    # F407 轮速是整数 RPM（1RPM≈4.08mm/s），低于 1RPM 会被截成 0；
    # 误差还在停车阈值外时给最小速度，避免"有指令但车不动"。
    ('min_xy_speed_m_s',     '平移最小速度 m/s',          0.0,  0.05, 0.001, 0.008, False),
    ('min_yaw_speed_deg_s',  '转向最小速度 °/s',          0.0,  10.0, 0.5, 2.0, False),
    ('ctrl_deadband_xy_mm',  'xy 死区 mm',               0.0,  20.0, 0.1, 0.5, False),
    ('ctrl_deadband_yaw_deg', 'yaw 死区 °',              0.0,  5.0, 0.01, 0.15, False),
    ('ctrl_deriv_tau',       '微分低通 τ (s)',           0.0,  0.5, 0.01, 0.1, False),
    ('ctrl_filter_tau',      '视觉低通 τ (s)',           0.0,  1.0, 0.01, 0.15, False),
    ('ctrl_stop_xy_mm',      '停车阈值 xy mm',           0.0,  20.0, 0.1, 1.0, False),
    ('ctrl_stop_yaw_deg',    '停车阈值 yaw °',           0.0,  5.0, 0.01, 0.35, False),
    ('ctrl_settle_s',        '停车后等待 s',             0.0,  2.0, 0.05, 0.2, False),
    # 位置环 / 航向环 Kp 不在这里重复调：calibrate 自动取 F407 调参页
    # 经 /tune_state 回传的 0x05 / 0x08。这里只留领先量限幅。
    ('max_lead_xy_mm',       '单拍领先量上限 mm',         0.0, 200.0, 5.0, 80.0, False),
    ('max_lead_yaw_deg',     '单拍航向领先上限 °',        0.0,  30.0, 0.5, 8.0, False),
    ('converge_tol_xy_mm',   '验收容差 xy mm',           0.0,  20.0, 0.5, 2.0, False),
    ('converge_tol_yaw_deg', '验收容差 yaw °',           0.0,  5.0, 0.1, 0.8, False),
    ('converge_hold_frames', '连续收敛帧数',              1,    30,  1,   5, True),
    ('timeout_s',            '单次矫正超时 s',            5.0, 120.0, 1.0, 45.0, False),
    # 中间圆环要对到的画面像素；默认 = 检测器参考环心（不是画面中心）。
    ('target_x',             '目标像素 X（中环）',        0.0, 1280.0, 1.0, 633.5, False),
    ('target_y',             '目标像素 Y（中环）',        0.0, 720.0, 1.0, 321.59, False),
    ('require_quality',      '严格质量门控 (0/1)',        0,     1,   1,   0, True),
]

CAL_GROUPS = [
    ('底盘对位 xy 环', ('ctrl_kp_xy', 'ctrl_ki_xy', 'ctrl_kd_xy')),
    ('底盘对位 yaw 环', ('ctrl_kp_yaw', 'ctrl_ki_yaw', 'ctrl_kd_yaw')),
    ('速度限幅 / 死区 / 滤波', ('max_xy_speed_m_s', 'max_yaw_speed_deg_s',
                              'min_xy_speed_m_s', 'min_yaw_speed_deg_s',
                              'ctrl_deadband_xy_mm', 'ctrl_deadband_yaw_deg',
                              'ctrl_deriv_tau', 'ctrl_filter_tau')),
    ('滞环 / 停车', ('ctrl_stop_xy_mm', 'ctrl_stop_yaw_deg', 'ctrl_settle_s')),
    ('位姿领先限幅（Kp 跟随调参页）', ('max_lead_xy_mm', 'max_lead_yaw_deg')),
    ('收敛 / 超时', ('converge_tol_xy_mm', 'converge_tol_yaw_deg',
                     'converge_hold_frames', 'timeout_s')),
    ('目标像素（中间环心）', ('target_x', 'target_y')),
    ('质量门控', ('require_quality',)),
]

# 舵机角度（上位机直接下发 /cmd_servo）：(键名, 显示名, 最小, 最大, 步长, 默认值)
# 默认值和固件上电初始角一致（RobotConfig.h：夹爪 45 / 载物盘 0）。
SERVO_PARAMS = [
    ('gripper', '夹爪',   0, 180, 1, 100),   # 与 RobotConfig.h SERVO_GRIPPER_INIT 一致
    ('plate',   '载物盘', 0, 180, 1, 180),   # 与 RobotConfig.h SERVO_PLATE_INIT 一致
]

# 云台标定：轴名、位置显示键
GIMBAL_AXES = (('Yaw', 'yaw'), ('Lift', 'lift'), ('Extend', 'ext'))


# ==================== ROS2 节点：负责和树莓派通信 ====================

class GuiRosNode(Node):
    """上位机自己的 ROS2 节点：发指令、收里程计/状态。"""

    def __init__(self):
        super().__init__('motion_gui')
        self.pub_load = self.create_publisher(String, '/motion_load', 10)
        self.pub_stop = self.create_publisher(Bool, '/motion_stop', 10)
        self.pub_tune = self.create_publisher(Float32MultiArray, '/cmd_tune', 10)
        self.pub_enable = self.create_publisher(Bool, '/cmd_enable', 10)
        # 底盘速度直通（旋转扫描用：原地转时只发 wz）
        self.pub_vel = self.create_publisher(Twist, '/cmd_vel', 10)
        # 绝对位姿（旋转扫描收尾用：把车头钉在精确角度上，抵消 F407
        # "Wz 积分目标比实测超前"造成的过冲）
        self.pub_pose = self.create_publisher(Pose2D, '/cmd_pose', 10)
        # 云台标定：置零 / 限位 / 松轴（和树莓派状态屏共用同一套话题）
        self.pub_gimbal_zero = self.create_publisher(Int32, '/cmd_gimbal_zero', 10)
        self.pub_gimbal_limit = self.create_publisher(Float32MultiArray, '/cmd_gimbal_limit', 10)
        self.pub_gimbal_release = self.create_publisher(Bool, '/cmd_gimbal_release', 10)
        # 舵机角度：[夹爪, 载物盘]（只发这两个，相机角度不动）
        self.pub_servo = self.create_publisher(Float32MultiArray, '/cmd_servo', 10)
        self.create_subscription(Odometry, '/odom', self._cb_odom, 10)
        self.create_subscription(String, '/motion_state', self._cb_state, 10)
        # 动作序列里的 spin_scan：motion_planner 广播 start/done，
        # 上位机收到就开始/结束攒雷达点云（雷达只有上位机这一个读者）。
        self.create_subscription(String, '/spin_scan', self._cb_spin_scan, 10)
        self.create_subscription(Int32MultiArray, '/robot_status', self._cb_status, 10)
        # PID 波形用的"目标值"：
        #   /cmd_pose   motion_planner 下发的目标位姿
        #   /cmd_gimbal 目标云台角度；/gimbal_state 是 F407 回传的实际角度
        self.create_subscription(Pose2D, '/cmd_pose', self._cb_pose_target, 10)
        self.create_subscription(Float32MultiArray, '/cmd_gimbal', self._cb_gimbal_target, 10)
        self.create_subscription(Float32MultiArray, '/gimbal_state', self._cb_gimbal_state, 10)
        self.create_subscription(Bool, '/f407_online', self._cb_online, 10)
        self.create_subscription(Float32MultiArray, '/tune_state', self._cb_tune_state, 10)
        # F407 当前生效的云台限位：[轴号, 是否有效, 下限, 上限]
        self.create_subscription(Float32MultiArray, '/gimbal_limits', self._cb_gimbal_limits, 10)
        # 里程计被视觉矫正重置（/set_odom 生效）时，f407_bridge 发来的坐标系平移量；
        # App 用它同步"车起点"锚点，保证场地↔里程计换算不变
        self.create_subscription(Pose2D, '/odom_shift', self._cb_odom_shift, 10)
        # 任务码（qr_scanner）：界面显示 + 预览占位符替换用
        self.create_subscription(String, '/task_code', self._cb_task_code, 10)
        self.create_subscription(String, '/task_code_decoded', self._cb_task_code_decoded, 10)

        # ---------------- 视觉参数同步（PC 上位机远程调参） ----------------
        # 滑杆改的是 vision/config/*.json；GUI 在 PC 上跑时本地文件 Pi 读不到，
        # 所以同时把改动发给 vision_node，由它写回 Pi 自己的 vision/config/。
        # config_state 是 TRANSIENT_LOCAL：后启动的 GUI 也能收到 Pi 当前的真实值。
        self.pub_vision_config = self.create_publisher(
            String, '/vision/config_set', 10)
        self.vision_configs = {}    # 文件名 -> Pi 上的完整配置（App 消费后清空）
        _cfg_qos = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/vision/config_state',
                                 self._cb_vision_config, _cfg_qos)

        # ---------------- Pi 侧权威调参存档 ----------------
        # f407_bridge 会把 /cmd_tune 落盘到 Pi 的 ~/.ros/tune_profile.json，并在这里
        # 广播。TRANSIENT_LOCAL：后启动的上位机也能立刻拿到 Pi 上真正生效的值，
        # 不会再拿本机（可能是默认或过期的）tune_profile.json 去覆盖 Pi。
        self.tune_profile = None    # {参数编号: 数值}，App 消费后清空
        self.create_subscription(String, '/tune_profile_state',
                                 self._cb_tune_profile, _cfg_qos)

        self.odom = None            # (x, y, theta) 米/米/弧度
        self.odom_t = 0.0           # 最后一次收到 /odom 的时刻（monotonic 秒），用来判断断连
        self.traj = []              # 历史轨迹 [(x,y), ...]（里程计系）
        self.motion_state = ''
        self.robot_status = None    # [state, err, mask]
        self.pose_target = None     # (x, y, theta) 米/米/弧度
        self.gimbal_target = None   # [yaw, lift, extend] 度
        self.gimbal_state = None    # [yaw, lift, extend] 度（相对 0 点）
        self.gimbal_limits = {}     # 轴号 -> (下限°, 上限°)
        self.gimbal_limits_valid = [False, False, False]
        self.online = False
        self.tune_ack = {}          # 参数编号 -> 407 回显的生效值
        self.odom_shift = None      # 待处理的里程计坐标系平移 (t_x, t_y, t_yaw)
        self.task_raw = ''          # 当前任务码（未扫到为空串）
        self.spin_scan_msg = None   # /spin_scan 事件（'start'/'done'），App 消费后清空
        self.task_code = None       # 解析结果 dict（batch1_colors 等）

    def _cb_odom(self, msg: Odometry):
        q = msg.pose.pose.orientation
        theta = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                           1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.odom = (msg.pose.pose.position.x, msg.pose.pose.position.y, theta)
        # 打个时间戳，界面用它判断"多久没收到了"
        self.odom_t = time.monotonic()
        self.traj.append((self.odom[0], self.odom[1]))
        if len(self.traj) > 4000:               # 别无限长
            del self.traj[:len(self.traj) - 4000]

    def _cb_state(self, msg: String):
        self.motion_state = msg.data

    def _cb_spin_scan(self, msg: String):
        """/spin_scan：motion_planner 的旋转扫描动作开始/结束。"""
        self.spin_scan_msg = str(msg.data or '').strip().lower()

    def _cb_status(self, msg: Int32MultiArray):
        if len(msg.data) >= 3:
            self.robot_status = list(msg.data[:3])

    def _cb_pose_target(self, msg: Pose2D):
        self.pose_target = (float(msg.x), float(msg.y), float(msg.theta))

    def _cb_gimbal_target(self, msg: Float32MultiArray):
        if len(msg.data) >= 3:
            self.gimbal_target = [float(v) for v in msg.data[:3]]

    def _cb_gimbal_state(self, msg: Float32MultiArray):
        if len(msg.data) >= 3:
            self.gimbal_state = [float(v) for v in msg.data[:3]]

    def _cb_gimbal_limits(self, msg: Float32MultiArray):
        if len(msg.data) >= 4:
            axis = int(round(msg.data[0]))
            if 0 <= axis <= 2:
                self.gimbal_limits[axis] = (float(msg.data[2]), float(msg.data[3]))
                self.gimbal_limits_valid[axis] = bool(msg.data[1])

    def _cb_online(self, msg: Bool):
        self.online = bool(msg.data)

    def _cb_tune_state(self, msg: Float32MultiArray):
        if len(msg.data) >= 2:
            self.tune_ack[int(round(msg.data[0]))] = float(msg.data[1])

    def _cb_tune_profile(self, msg: String):
        """f407_bridge 广播的 Pi 侧调参存档；App 在 _refresh 里消费。"""
        try:
            payload = json.loads(msg.data)
        except Exception:  # noqa: BLE001
            return
        tune = payload.get('tune') if isinstance(payload, dict) else None
        if not isinstance(tune, dict):
            return
        parsed = {}
        for key, value in tune.items():
            try:
                parsed[int(key)] = float(value)
            except (TypeError, ValueError):
                continue
        self.tune_profile = parsed

    def _cb_odom_shift(self, msg: Pose2D):
        """里程计被视觉矫正重置（calibrate 指令生效）：记下坐标系平移量，由
        App 在刷新循环里同步"车起点"锚点。可能连续来多次，只保留最新一次。"""
        self.odom_shift = (float(msg.x), float(msg.y), float(msg.theta))

    def _cb_task_code(self, msg: String):
        self.task_raw = str(msg.data)

    def _cb_task_code_decoded(self, msg: String):
        try:
            data = json.loads(msg.data)
        except Exception:  # noqa: BLE001
            return
        self.task_code = data if isinstance(data, dict) else None

    # ---------------- 视觉参数同步（PC 上位机远程调参） ----------------

    def _cb_vision_config(self, msg: String):
        """vision_node 广播的 Pi 端真实参数；App 在 _refresh 里消费。"""
        try:
            payload = json.loads(msg.data)
        except Exception:  # noqa: BLE001
            return
        if not isinstance(payload, dict):
            return
        name = str(payload.get('file') or '')
        data = payload.get('data')
        if name and isinstance(data, dict):
            self.vision_configs[name] = data

    def push_vision_config(self, filename: str, patch: dict) -> bool:
        """把拖过的视觉参数发给树莓派。返回 False = 没发现 vision_node。"""
        if not patch:
            return True
        self.pub_vision_config.publish(String(data=json.dumps(
            {'file': filename, 'patch': patch}, ensure_ascii=False)))
        return self.pub_vision_config.get_subscription_count() > 0

    def send_sequence(self, commands: list) -> bool:
        """下发一段指令序列。返回 False = 等了几秒还是没发现 /motion_load 的订阅者。

        为什么要等：ROS 2 的「发现」是异步的。树莓派那边刚起、或者网络抖一下，
        上位机这边可能还没看到 motion_planner 的订阅，计数是 0。
        以前一读到 0 就直接拒发，结果车明明是好的却怎么点都不动。
        现在先等最多 3 秒；等不到也照样发出去（没人听也没坏处），
        只是返回 False 提醒一句。
        """
        found = False
        for _ in range(30):                    # 30 × 0.1 秒 = 最多等 3 秒
            if self.pub_load.get_subscription_count() > 0:
                found = True
                break
            time.sleep(0.1)
        # 执行前重新使能：底部【停止】会整车失能，不重新使能的话下发后车不动
        self.send_enable(True)
        s = String()
        s.data = json.dumps(commands, ensure_ascii=False)
        self.pub_load.publish(s)
        return found

    def send_stop(self):
        """■ 停止：状态机停在原地，同时整车失能（和手柄 B 键同一套效果）。"""
        b = Bool()
        b.data = True
        self.pub_stop.publish(b)
        self.send_enable(False)

    def send_enable(self, en: bool):
        self.pub_enable.publish(Bool(data=bool(en)))

    def send_vel(self, vx: float = 0.0, vy: float = 0.0, wz_rad: float = 0.0):
        """直接发底盘速度（m/s、m/s、rad/s）。旋转扫描用它让车原地转。

        注意：PI_CMD_VEL 会清掉 F407 里的位姿目标（PosTarget.Valid），
        所以旋转扫描必须等动作序列停着的时候跑，别和 /cmd_pose 抢。
        """
        t = Twist()
        t.linear.x = float(vx)
        t.linear.y = float(vy)
        t.angular.z = float(wz_rad)
        self.pub_vel.publish(t)

    def send_pose(self, x_m: float, y_m: float, theta_rad: float):
        """发绝对位姿（米/米/弧度，F407 里程计系）。

        旋转扫描收尾用：VEL 只能给角速度，F407 把 Wz 积分成航向目标，实测 yaw
        比目标滞后 ω/head_kp；停 VEL 后车还会追着那个超前目标转过去。发一帧
        POSE 把航向目标直接设成目标角度，车才停在设定值上。
        注意顺序：先发 VEL 0 清掉残留 wz（VEL 会清 PosTarget.Valid），再发 POSE。
        """
        p = Pose2D()
        p.x = float(x_m)
        p.y = float(y_m)
        p.theta = float(theta_rad)
        self.pub_pose.publish(p)

    def send_gimbal_zero(self, mask: int = 0x07):
        """把云台三轴当前位置定义成 0 点（电机掉电不保存位置）。"""
        self.pub_gimbal_zero.publish(Int32(data=int(mask) & 0x07))

    def send_gimbal_limits(self, limits: dict):
        """limits: 轴号 -> (下限°, 上限°)。和状态屏示教结果走同一条通道。"""
        for axis in range(3):
            if axis not in limits:
                continue
            lo, hi = limits[axis]
            self.pub_gimbal_limit.publish(
                Float32MultiArray(data=[float(axis), float(lo), float(hi)]))

    def send_gimbal_release(self, en: bool):
        self.pub_gimbal_release.publish(Bool(data=bool(en)))

    def send_tune(self, param_id: int, value: float) -> bool:
        """发一项调参。motion 链路没起来时也不要报错，只是没人转发。"""
        m = Float32MultiArray()
        m.data = [float(param_id), float(value)]
        self.pub_tune.publish(m)
        return True

    def send_servo(self, gripper: float, plate: float):
        """下发夹爪 / 载物盘角度（0~180°）。只发前两个元素，相机角度不动。"""
        self.pub_servo.publish(
            Float32MultiArray(data=[float(gripper), float(plate)]))


# ==================== tkinter 界面 ====================

class RosLidar:
    """把 Pi 上 d6_lidar 发布的 LaserScan 适配成 D6Lidar 的 on_frame 接口。

    角度约定：Pi 节点发的是【设备原始角】（0..360°，D6 顺时针为正），
    所以上位机继续用 field.angle_cw / angle_sign 和 mount_rel，不双重取反。
    """

    def __init__(self, node, topic, on_frame, on_log=None):
        self.node = node
        self.topic = topic
        self.on_frame = on_frame
        self.on_log = on_log or (lambda s: None)
        self.error = ''
        self._step = 0.9
        self._sub = node.create_subscription(
            LaserScan, topic, self._cb, qos_profile_sensor_data)
        self.on_log(f'订阅 {topic}（Pi 上的 d6_lidar 节点）')

    def open(self):
        return True

    def close(self):
        try:
            self.node.destroy_subscription(self._sub)
        except Exception:  # noqa: BLE001
            pass
        self._sub = None
        self.on_log('已退订雷达话题（Pi 节点继续运行）')

    def step_deg(self):
        return self._step

    def _cb(self, msg):
        inc = float(msg.angle_increment)
        a0 = float(msg.angle_min)
        if inc > 0:
            self._step = math.degrees(inc)
        ints = msg.intensities
        pts = []
        for i, r in enumerate(msg.ranges):
            if not math.isfinite(r) or r <= 0.0:
                continue
            a = math.degrees(a0 + i * inc)
            inten = ints[i] if i < len(ints) else 0
            pts.append((a, r * 1000.0, inten))
        if pts:
            # Pi 节点每条消息是一整圈，所以 ring=True
            self.on_frame(pts, True)


class App:
    def __init__(self, root: tk.Tk, node: GuiRosNode):
        self.root = root
        self.node = node

        # ---------- 场地 / 地图模型 ----------
        self.cfg_path = CFG_PATH
        self.cfg = mapping.load_config(self.cfg_path)
        self.field = mapping.FieldModel(self.cfg)
        self.grid = mapping.Grid(self.field)
        self.mask = self.grid.build_drivable()

        rs = self.cfg.get("robot_start", {}) or {}
        self.robot_start = (float(rs.get("x", self.field.lidar_x)),
                            float(rs.get("y", self.field.lidar_y)),
                            float(rs.get("yaw_deg", self.field.lidar_yaw)))

        # 新坐标系下里程计 = 固定场地坐标：车在启停区1 时 odom=(0.15,0.15,0)，
        # 在启停区2 时 (0.15,2.25,0)。任务开头的 init 会发 /set_odom 把 odom
        # 写成这个值；这里先把锚点设好，界面/规划在 init 生效前也能用。
        self.odom_start = [self.robot_start[0] / 1000.0,
                           self.robot_start[1] / 1000.0,
                           self.robot_start[2]]
        self._last_car_pose = None
        # init 自己会把 odom 设成目标值；GUI 锚点已经是目标，不能再叠加一次 shift。
        self._ignore_next_odom_shift = False
        self.start_zone = (self.cfg.get('mission', {}) or {}).get('start_zone', '') \
            or (self.field.start_zones[0]['name'] if self.field.start_zones else '')

        # 车体是 300x300 的正方形（field.json: robot.size_mm）。
        # 只用于画图，按真实尺寸画才能一眼看出会不会蹭墙/蹭黄块。
        self.robot_size = float(self.cfg.get("robot", {}).get("size_mm", 300.0))

        # ---------- 雷达 / 规划状态 ----------
        self.raw_points = []        # (设备角, 距离, 强度)
        self.points = []            # 世界坐标 [(x, y, 强度)]
        self.obstacles = []
        self.blocked_cells = set()  # 整格不能通车的 5×5 格
        self.plan = None            # 最近一次单点规划
        self.mission_legs = []
        self.mission_total = 0.0
        self.goal_world = None
        self._last_plan_kind = None   # 'single' = 单点规划，'mission' = 九点全程
        # 模拟执行用：没有真车时让车在图上沿着规划路径一步步走
        self.sim_pose = None        # (x, y, yaw_deg) 场地系；None = 不模拟
        self.play_pts = None        # 待播放的位姿序列
        self.play_i = 0
        self.play_after = None      # tk.after 的句柄，用来取消
        self.lidar = None
        self.lidar_q = queue.Queue()
        self.scanning = False
        self.scan_revs_done = 0
        self.scan_target_revs = int(self.cfg["scan"]["revolutions"])

        # ---------- 旋转扫描（车原地转 + 雷达边转边扫） ----------
        # 车不动时只能用"雷达安装位姿"这一个静态偏移，转到别的朝向就全错；
        # 旋转扫描改成每帧取一次车头角，把点云按当拍位姿放回场地系，
        # 几何换算全在 spin_scan.py（有自测：python3 spin_scan.py）。
        sp = self.cfg["scan"].get("spin", {}) or {}
        self.spinning = False
        self.spin = None            # spin_scan.SpinScan 实例
        self.spin_t0 = 0.0          # 上一拍的时刻（算 dt / 超时）
        self.spin_max_s = 0.0       # 整段扫描的兜底超时
        self.spin_last_yaw = None
        self.spin_speed = float(sp.get("speed_dps", spin_scan.DEFAULT_SPEED_DPS))
        self.spin_target = float(sp.get("target_deg", spin_scan.DEFAULT_TARGET_DEG))
        self.spin_sign = float(sp.get("sign", spin_scan.SIGN_AUTO))
        self.spin_abs = None        # 目标雷达绝对朝向°；None = 按"总转角"转
        self.spin_target_field = None  # 车头最终场地朝向°（收尾 POSE 用）
        self.spin_passive = False   # True = 车由 motion_planner 的 spin_scan 动作转
        # 动作序列触发的那次扫描结束后，断开雷达串口（D6 停转电机、释放 ttyUSB0）。
        # 手动按【④】不关：调参要反复扫，每扫一次都重连太烦。
        self.spin_close_after = bool(sp.get("close_after_action", True))
        self.lidar_fov = float(sp.get("fov_deg", spin_scan.DEFAULT_FOV_DEG))
        # 雷达相对车体的安装偏置（车体系：车头 +x、车左 +y，mm / 度）
        mr = (self.cfg.get("lidar", {}) or {}).get("mount_rel", {}) or {}
        self.lidar_dx = float(mr.get("dx_mm", 0.0))
        self.lidar_dy = float(mr.get("dy_mm", 0.0))
        self.lidar_dyaw = float(mr.get("yaw_deg", 0.0))
        self.lidar_on_car = bool((self.cfg.get("lidar", {}) or {}).get("on_car", True))

        self._last_hover = None
        self._last_odom = None
        self._need_redraw = True

        self.commands = []          # 动作序列编辑器里的指令

        # ---------- 九节点动作序列 ----------
        self.nodes = self._load_nodes()
        self.node_sel = 0
        self._nodes_dirty = False
        if not os.path.exists(NODES_PATH):
            self._save_nodes()      # 第一次运行生成 nodes.json，方便直接改文件

        # ---------- PID 调参 ----------
        # 滑杆值镜像。407 上电默认值必须和 TUNE_PARAMS 的默认值一致；
        # 收到 /f407_online 由 False→True 时自动把全部值重发一遍，
        # 防止 407 重启后参数悄悄回到默认。
        self.tune = {key: float(default) for (_, key, _, _, _, _, default, _) in TUNE_PARAMS}
        self._load_tune_profile()   # 有上次保存的调参就覆盖默认值
        self._tune_ids = {key: pid for (pid, key, *_rest) in TUNE_PARAMS}
        self._tune_scales = {}
        self._tune_pending = {}
        self._tune_after = None
        self._tune_was_online = False
        # 这次会话里用户亲手拖过的键：Pi 存档同步时不覆盖它们（否则拖动瞬间
        # 收到一条稍早的存档，滑杆会被拽回去）。
        self._tune_dirty = set()
        self._tune_from_pi = False      # 已经拿到 Pi 的权威存档
        self._tune_online_since = None  # F407 本次上线的时刻（等存档用）
        self.tune_status = tk.StringVar(value='调参：等待 /f407_online…')

        # ---------- 视觉跟踪 PID（color_pick 速度环，存 vision/config/track_pid.json） ----------
        self.track_tune = {key: float(default)
                           for (key, _label, _lo, _hi, _step, default, _is_int) in TRACK_PARAMS}
        self._load_track_profile()   # 有上次保存的就覆盖默认值
        self.track_scales = {}
        self._track_after = None
        self._track_applying = False
        # 用户这次真正拖过的滑块。保存时只写这些键 —— 否则界面上这份（启动时
        # 读的快照）会把运行中手改的 track_pid.json 全部覆盖回去：比如手改
        # target_x 后再动一下 kp 滑块，目标像素就被悄悄写回启动时的旧值。
        self._track_dirty = set()
        self.track_status = tk.StringVar(value='')

        # ---------- 视觉对环 PID（vision_put 速度环，存 vision/config/vision_put.json） ----------
        self.put_tune = {key: float(default)
                         for (key, _label, _lo, _hi, _step, default, _is_int) in PUT_PARAMS}
        self._load_put_profile()
        self.put_scales = {}
        self._put_after = None
        self._put_applying = False
        self._put_dirty = set()
        self.put_status = tk.StringVar(value='')

        # ---------- 视觉矫正参数（calibrate 用，存 vision/config/calibrate.json） ----------
        self.cal_tune = {key: float(default)
                         for (key, _label, _lo, _hi, _step, default, _is_int) in CAL_PARAMS}
        self._load_cal_profile()
        self.cal_scales = {}
        self._cal_after = None
        self._cal_applying = False
        self._cal_dirty = set()
        self.cal_status = tk.StringVar(value='')

        # ---------- 舵机角度（夹爪/载物盘，上位机直接 /cmd_servo） ----------
        self.servo_vals = {key: float(default)
                           for (key, _label, _lo, _hi, _step, default) in SERVO_PARAMS}
        self._load_servo_profile()
        self.servo_scales = {}
        self._servo_after = None
        self._servo_applying = False
        self.servo_status = tk.StringVar(value='')

        # ---------- 波形历史（10Hz 采样，各存 60 秒） ----------
        self.wave_pos = deque(maxlen=600)      # (目标x, 目标y, 实际x, 实际y)
        self.wave_yaw = deque(maxlen=600)      # (目标yaw°, 实际yaw°)
        self.wave_gimbal = deque(maxlen=600)   # (目标y,l,e, 实际y,l,e)
        self.wave_mode = tk.StringVar(value='pos')
        self.wave_axis = tk.IntVar(value=0)

        root.title('智能搬运上位机 — 动作序列 / 雷达地图 / 九节点 / PID 调参')
        root.geometry('1500x940')
        self._build_ui()
        self._refresh()

    # ==================== 界面 ====================

    def _build_ui(self):
        self.status = tk.StringVar(
            value='就绪。没雷达就勾【模拟雷达】点【连接并开始】；'
                  '底部【▶ 执行】按当前页签执行，【■ 停止】随时停车。')
        ttk.Label(self.root, textvariable=self.status, relief=tk.SUNKEN,
                  anchor='w', padding=4).pack(side=tk.BOTTOM, fill=tk.X)

        # ---------- 底部：只留 执行 / 停止 ----------
        bottom = ttk.Frame(self.root, padding=(8, 5))
        bottom.pack(side=tk.BOTTOM, fill=tk.X)
        ttk.Button(bottom, text='▶ 执行', width=12,
                   command=self.execute_current).pack(side=tk.LEFT, padx=(4, 8))
        ttk.Button(bottom, text='■ 停止', width=12,
                   command=self.node.send_stop).pack(side=tk.LEFT)
        self.exec_hint = tk.StringVar(value='执行：动作序列（当前页签）')
        ttk.Label(bottom, textvariable=self.exec_hint,
                  foreground='#555').pack(side=tk.LEFT, padx=16)

        body = ttk.Frame(self.root)
        body.pack(side=tk.TOP, fill=tk.BOTH, expand=True)

        left = ttk.Frame(body, padding=6)
        left.pack(side=tk.LEFT, fill=tk.Y)
        self.nb = ttk.Notebook(left)
        self.nb.pack(fill=tk.BOTH, expand=True)
        self._build_seq_tab()
        self._build_map_tab_controls()
        self._build_nodes_tab()
        self._build_tune_tab()
        self.nb.bind('<<NotebookTabChanged>>', lambda e: self._on_tab_changed())

        # ---------- 右侧：地图画面 / 调参波形，按页签切换 ----------
        self.right = ttk.Frame(body)
        self.right.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        self.map_frame = ttk.Frame(self.right)
        self.wave_frame = ttk.Frame(self.right)

        self.pose_var = tk.StringVar(value='当前位姿: 未收到 /odom')
        self.state_var = tk.StringVar(value='状态机: —')
        self.plan_var = tk.StringVar(value='')
        ttk.Label(self.map_frame, textvariable=self.plan_var, anchor='w',
                  foreground=C_PATH, wraplength=1000).pack(side=tk.BOTTOM, fill=tk.X, padx=8)
        ttk.Label(self.map_frame, textvariable=self.state_var, anchor='w',
                  foreground='#444').pack(side=tk.BOTTOM, fill=tk.X, padx=8)
        ttk.Label(self.map_frame, textvariable=self.pose_var, anchor='w',
                  foreground='#222').pack(side=tk.BOTTOM, fill=tk.X, padx=8)

        self.canvas = tk.Canvas(self.map_frame, bg=C_BG, highlightthickness=0)
        self.canvas.pack(fill=tk.BOTH, expand=True, padx=8, pady=(8, 2))
        self.canvas.bind('<Button-1>', self.on_click)
        self.canvas.bind('<Motion>', self.on_motion)
        self.canvas.bind('<Leave>', lambda e: self._clear_hover())
        self.canvas.bind('<Configure>', lambda e: self._redraw())

        self._build_wave_panel()
        self.map_frame.pack(fill=tk.BOTH, expand=True)

    # ---------- 页签 1：动作序列 ----------

    def _build_seq_tab(self):
        tab = ttk.Frame(self.nb, padding=6)
        self.nb.add(tab, text='动作序列')

        ttk.Label(tab, text='动作序列（从上到下依次执行）',
                  font=('', 11, 'bold')).pack(anchor='w')
        # EXTENDED：Ctrl/Shift 多选，方便一次删多条；exportselection=False
        # 防止焦点移到按钮上时 Tk 把选中项清掉（否则"选中再点删除"会失效）。
        self.listbox = tk.Listbox(tab, width=44, height=16,
                                  selectmode=tk.EXTENDED,
                                  exportselection=False)
        self.listbox.pack(fill=tk.BOTH, expand=True, pady=4)

        # 编辑器和【节点动作序列】共用同一套控件生成逻辑，只是目标列表不同
        self.seq_editor = self._make_action_editor(
            tab, self.listbox, lambda: self.commands, lambda: None, width=42)

        iorow = ttk.Frame(tab)
        iorow.pack(fill=tk.X, pady=2)
        ttk.Button(iorow, text='导入JSON', command=self.import_json).pack(side=tk.LEFT, padx=2)
        ttk.Button(iorow, text='导出JSON', command=self.export_json).pack(side=tk.LEFT, padx=2)

    # ---------- 通用动作编辑器（动作序列页 / 节点动作序列页共用） ----------

    def _make_action_editor(self, parent, listbox, get_cmds, on_change, width=44):
        """生成"类型下拉 + 参数输入 + 添加/上移/下移/删除/清空"这一套控件。

        get_cmds() 返回当前页签正在编辑的 list（直接原地修改）；
        on_change() 在内容变化后调用（节点页用它自动存盘）。
        """
        addrow = ttk.Frame(parent)
        addrow.pack(fill=tk.X, pady=2)
        entry = ttk.Entry(addrow)
        hint = ttk.Label(parent, text='', foreground='gray', wraplength=width * 7)

        def on_type(name):
            cmd_type.set(name)          # 程序里直接调 on_type 时也保证类型同步
            hint.config(text=f"参数：{COMMAND_TYPES[name]['params']}  —  "
                             f"{COMMAND_TYPES[name]['hint']}")
            # 转速只对 spin_scan 有意义：插在 hint（参数提示）之前，别挤到按钮行下面
            if COMMAND_TYPES[name].get('speed'):
                spinrow.pack(fill=tk.X, pady=1, before=hint)
            else:
                spinrow.pack_forget()

        cmd_type = tk.StringVar(value='move')
        menu = ttk.OptionMenu(addrow, cmd_type, 'move', *COMMAND_TYPES.keys(),
                              command=on_type)
        menu.configure(width=9)
        menu.pack(side=tk.LEFT)
        entry.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=4)
        hint.pack(anchor='w')

        # 转速行（选 spin_scan 时才出现）：留空就交给 planner 用默认值，
        # 填了就写进指令的 speed_dps，跟着这条动作走、导出 JSON 也带着。
        spinrow = ttk.Frame(parent)
        ttk.Label(spinrow, text='转速 °/s').pack(side=tk.LEFT)
        spin_entry = ttk.Entry(spinrow, width=7)
        spin_entry.pack(side=tk.LEFT, padx=(4, 6))
        ttk.Label(spinrow, foreground='gray',
                  text='留空 = 默认 30｜建议 15~45').pack(side=tk.LEFT)

        on_type('move')

        def build_entry_cmd():
            """把"类型 + 参数输入框 + 转速框"变成一条指令；失败返回 None。"""
            try:
                cmd = build_cmd(cmd_type.get(), entry.get())
            except Exception as e:  # noqa: BLE001
                messagebox.showerror('参数错误', f'参数解析失败：{e}')
                return None
            # spin_scan 的转速框：填了就写进 speed_dps（覆盖参数里的第 2 个值）
            if cmd.get('cmd') == 'spin_scan':
                txt = spin_entry.get().strip()
                if txt:
                    try:
                        sp = float(txt)
                    except ValueError:
                        messagebox.showerror('参数错误', f'转速要填数字：{txt!r}')
                        return None
                    if not (5.0 <= sp <= 90.0):
                        messagebox.showerror(
                            '参数错误',
                            f'转速 {sp:g} 超出范围（planner 限制 5~90，'
                            f'建议 15~45；再快远处点云会拖成扇形）')
                        return None
                    cmd['speed_dps'] = sp
            return cmd

        def add():
            """追加到序列末尾。"""
            cmd = build_entry_cmd()
            if cmd is None:
                return
            cmds = get_cmds()
            cmds.append(cmd)
            listbox.insert(tk.END, self._cmd_text(cmd))
            entry.delete(0, tk.END)
            # 滚到新加的那条并选中，否则长序列里看不到刚加的动作。
            listbox.selection_clear(0, tk.END)
            listbox.selection_set(tk.END)
            listbox.activate(tk.END)
            listbox.see(tk.END)
            on_change()

        def insert_cmd():
            """插入到**选中项之后**；没有选中就追加到末尾。"""
            cmd = build_entry_cmd()
            if cmd is None:
                return
            cmds = get_cmds()
            sel = listbox.curselection()
            pos = sel[-1] + 1 if sel else len(cmds)
            pos = max(0, min(pos, len(cmds)))
            cmds.insert(pos, cmd)
            self._reload_actions(listbox, cmds)
            entry.delete(0, tk.END)
            listbox.selection_clear(0, tk.END)
            listbox.selection_set(pos)
            listbox.activate(pos)
            listbox.see(pos)
            on_change()

        editrow = ttk.Frame(parent)
        editrow.pack(fill=tk.X, pady=3)

        def move(direction):
            sel = listbox.curselection()
            if not sel:
                return
            i = sel[0]
            j = i + direction
            cmds = get_cmds()
            if not (0 <= j < len(cmds)):
                return
            cmds[i], cmds[j] = cmds[j], cmds[i]
            self._reload_actions(listbox, cmds)
            # _reload_actions 会 delete+insert 整个列表，Tk 默认把视图滚回顶部。
            # 必须重新选中移动后的那一行并 see()，否则长序列里看不到它移到哪了。
            listbox.selection_clear(0, tk.END)
            listbox.selection_set(j)
            listbox.activate(j)
            listbox.see(j)
            on_change()

        def delete():
            """删除所有选中项（支持 Ctrl/Shift 多选）。"""
            sel = listbox.curselection()
            if not sel:
                return
            cmds = get_cmds()
            for i in sorted(sel, reverse=True):
                if 0 <= i < len(cmds):
                    del cmds[i]
            self._reload_actions(listbox, cmds)
            if cmds:
                # 选中删除位置附近的一行，保持视图在操作处而不是跳回第一行。
                pos = min(min(sel), len(cmds) - 1)
                listbox.selection_clear(0, tk.END)
                listbox.selection_set(pos)
                listbox.activate(pos)
                listbox.see(pos)
            on_change()

        def clear():
            get_cmds().clear()
            self._reload_actions(listbox, get_cmds())
            on_change()

        def duplicate(count):
            """把选中的动作原地复制 count 份，插在它后面。"""
            sel = listbox.curselection()
            if not sel:
                messagebox.showinfo('复制', '先在列表里选中一条动作', parent=listbox)
                return
            i = sel[0]
            cmds = get_cmds()
            if not (0 <= i < len(cmds)):
                return
            new = [copy.deepcopy(cmds[i]) for _ in range(max(1, int(count)))]
            cmds[i + 1:i + 1] = new
            self._reload_actions(listbox, cmds)
            listbox.selection_clear(0, tk.END)
            for k in range(i + 1, i + 1 + len(new)):
                listbox.selection_set(k)
            listbox.see(i + len(new))
            on_change()

        def duplicate_many():
            sel = listbox.curselection()
            if not sel:
                messagebox.showinfo('批量复制', '先在列表里选中一条动作', parent=listbox)
                return
            n = simpledialog.askinteger(
                '批量复制', '复制多少份（插在选中项后面）？', parent=listbox,
                initialvalue=2, minvalue=1, maxvalue=200)
            if n:
                duplicate(n)

        def edit_selected(event=None):
            """双击某条动作 → 弹出参数编辑框。

            双击时 tk 是先触发本函数、后执行 Listbox 自己的"点击选中"，
            所以这里按鼠标坐标取行号，不能只看 curselection（可能是上一条）。
            """
            if event is not None:
                try:
                    i = listbox.index(f'@{event.x},{event.y}')
                except tk.TclError:
                    return
                if i is None or not (0 <= i < listbox.size()):
                    return
            else:
                sel = listbox.curselection()
                if not sel:
                    return
                i = sel[0]
            listbox.selection_clear(0, tk.END)
            listbox.selection_set(i)
            self._edit_action_dialog(listbox, get_cmds(), i, on_change)

        listbox.bind('<Double-Button-1>', edit_selected)

        ttk.Button(addrow, text='＋添加', command=add).pack(side=tk.LEFT)
        ttk.Button(addrow, text='插入', command=insert_cmd).pack(
            side=tk.LEFT, padx=(2, 0))
        # 多选开关：默认开（Ctrl/Shift 选多条一起删）。关掉就退回单选。
        multi_var = tk.BooleanVar(value=True)

        def toggle_multi():
            listbox.configure(selectmode=(tk.EXTENDED if multi_var.get()
                                          else tk.BROWSE))
            if not multi_var.get():
                sel = listbox.curselection()
                listbox.selection_clear(0, tk.END)
                if sel:
                    listbox.selection_set(sel[0])

        ttk.Button(editrow, text='上移', command=lambda: move(-1)).pack(side=tk.LEFT, padx=2)
        ttk.Button(editrow, text='下移', command=lambda: move(+1)).pack(side=tk.LEFT, padx=2)
        ttk.Button(editrow, text='删除', command=delete).pack(side=tk.LEFT, padx=2)
        ttk.Button(editrow, text='复制', command=lambda: duplicate(1)).pack(side=tk.LEFT, padx=2)
        ttk.Button(editrow, text='批量复制', command=duplicate_many).pack(side=tk.LEFT, padx=2)
        ttk.Button(editrow, text='清空', command=clear).pack(side=tk.LEFT, padx=2)
        ttk.Checkbutton(editrow, text='多选', variable=multi_var,
                        command=toggle_multi).pack(side=tk.LEFT, padx=2)
        ttk.Label(editrow, text='双击改参数', foreground='gray').pack(
            side=tk.RIGHT, padx=4)
        return {'type': cmd_type, 'entry': entry, 'hint': hint,
                'spin_entry': spin_entry, 'spin_row': spinrow,
                'on_type': on_type, 'add': add, 'multi_var': multi_var}

    # ---------- 双击编辑单条动作 ----------

    @staticmethod
    def _val_to_str(val):
        if isinstance(val, bool):
            return 'true' if val else 'false'
        return '' if val is None else str(val)

    @staticmethod
    def _coerce_val(text, old):
        """按原值类型把输入框里的字符串转回去（bool/int/float/str）。"""
        text = text.strip()
        if isinstance(old, bool):
            return text.lower() in ('1', 'true', 'on', 'yes', 'y', '是', '开')
        if isinstance(old, int):
            return int(float(text))
        if isinstance(old, float):
            return float(text)
        return text

    def _edit_action_dialog(self, listbox, cmds, index, on_change):
        """双击动作时弹出的参数编辑框：每个字段一行，改完按"确定"。"""
        if not (0 <= index < len(cmds)):
            return
        cmd = cmds[index]
        name = cmd.get('cmd', '?')

        win = tk.Toplevel(self.root)
        win.title(f'编辑第 {index + 1} 条：{name}')
        win.transient(self.root)

        ttk.Label(win, text=f'类型：{name}（只改参数，不改类型）',
                  font=('', 10, 'bold')).grid(
            row=0, column=0, columnspan=2, sticky='w', padx=8, pady=(10, 4))

        entries = {}
        r = 1
        items = [(k, v) for k, v in cmd.items() if k != 'cmd']
        # spin_scan 没填过转速时也给它留一行：留空 = 用 planner 的默认值，
        # 填数字就写进 speed_dps（否则这条动作永远调不了速）。
        if name == 'spin_scan' and not any(k == 'speed_dps' for k, _ in items):
            items.append(('speed_dps', None))
        for key, val in items:
            ttk.Label(win, text=key).grid(row=r, column=0, sticky='e',
                                          padx=(8, 4), pady=2)
            var = tk.StringVar(value=self._val_to_str(val))
            e = ttk.Entry(win, textvariable=var, width=38)
            e.grid(row=r, column=1, sticky='we', padx=(0, 8), pady=2)
            entries[key] = (var, val)
            if len(entries) == 1:
                e.focus_set()
                e.select_range(0, tk.END)
            r += 1
        if name == 'spin_scan':
            ttk.Label(win, foreground='gray', justify='left',
                      text='speed_dps 留空 = 用 vehicle.yaml 的 spin_scan_speed_dps'
                           '（30°/s），建议 15~45').grid(
                row=r, column=0, columnspan=2, sticky='w', padx=8)
            r += 1
        if not entries:
            ttk.Label(win, text='（这条动作没有参数）').grid(
                row=r, column=0, columnspan=2, pady=8)
        win.columnconfigure(1, weight=1)

        def ok(_event=None):
            new = {'cmd': name}
            try:
                for key, (var, old) in entries.items():
                    txt = var.get().strip()
                    if old is None and txt == '':
                        continue        # 留空 = 不加这个字段，交给默认值
                    new[key] = (float(txt) if old is None
                                else self._coerce_val(var.get(), old))
                if 'speed_dps' in new:
                    sp = float(new['speed_dps'])
                    if not (5.0 <= sp <= 90.0):
                        raise ValueError(f'转速 {sp:g} 超出 5~90（建议 15~45）')
                    new['speed_dps'] = sp
            except Exception as error:  # noqa: BLE001
                messagebox.showerror('参数错误', f'{error}', parent=win)
                return
            cmds[index] = new
            self._reload_actions(listbox, cmds)
            listbox.selection_clear(0, tk.END)
            listbox.selection_set(index)
            listbox.see(index)
            on_change()
            win.destroy()

        btns = ttk.Frame(win)
        btns.grid(row=r, column=0, columnspan=2, pady=10)
        ttk.Button(btns, text='确定', command=ok).pack(side=tk.LEFT, padx=4)
        ttk.Button(btns, text='取消', command=win.destroy).pack(side=tk.LEFT, padx=4)
        win.bind('<Return>', ok)
        win.bind('<Escape>', lambda e: win.destroy())

        # Wayland 下 Toplevel 还没 map 出来就 grab_set 会抛
        # "grab failed: window not viewable"，把整个双击回调带崩。
        # 等窗口真正显示后再抢焦点；抢不到也不影响编辑，只是不模态。
        def _grab():
            try:
                win.grab_set()
            except tk.TclError:
                pass

        win.after(80, _grab)
        try:
            win.focus_force()
        except tk.TclError:
            pass

    def _reload_actions(self, listbox, cmds):
        listbox.delete(0, tk.END)
        for c in cmds:
            listbox.insert(tk.END, self._cmd_text(c))

    # ---------- 页签 3：九节点动作序列 ----------

    def _default_nodes(self):
        """nodes.json 不存在时，按 field.json 的 mission.route 生成默认 9 个节点。"""
        route = list(self.cfg.get('mission', {}).get('route') or [])
        if len(route) < 2:
            route = ['起点', '扫码区', '原料区', '粗加工区', '暂存区',
                     '原料区', '粗加工区', '暂存区', '起点']
        return [{'name': f'{i + 1}. {n}', 'route': n, 'actions': []}
                for i, n in enumerate(route)]

    def _load_nodes(self):
        try:
            with open(NODES_PATH, 'r', encoding='utf-8') as f:
                data = json.load(f)
            nodes = data.get('nodes') if isinstance(data, dict) else data
            if not isinstance(nodes, list) or not nodes:
                raise ValueError('nodes 为空')
            for i, n in enumerate(nodes):
                if not isinstance(n, dict):
                    raise ValueError('节点格式错误')
                n.setdefault('name', f'{i + 1}. {n.get("route", "?")}')
                n.setdefault('route', '')
                acts = n.get('actions')
                n['actions'] = acts if isinstance(acts, list) else []
            return nodes
        except FileNotFoundError:
            return self._default_nodes()
        except Exception as e:  # noqa: BLE001
            if hasattr(self, 'status'):
                self._set_status(f'nodes.json 读取失败（{e}），用默认九点')
            return self._default_nodes()

    def _save_nodes(self):
        try:
            with open(NODES_PATH, 'w', encoding='utf-8') as f:
                json.dump({'nodes': self.nodes}, f, ensure_ascii=False, indent=2)
            self._nodes_dirty = False
        except Exception as e:  # noqa: BLE001
            if hasattr(self, 'status'):
                self._set_status(f'节点序列保存失败：{e}')

    def _build_nodes_tab(self):
        tab = ttk.Frame(self.nb, padding=6)
        self.nb.add(tab, text='节点动作序列')

        ttk.Label(tab, text='九节点动作序列（按 mission.route 顺序走）',
                  font=('', 11, 'bold')).pack(anchor='w')
        ttk.Label(tab, foreground='#666',
                  text='选中一个节点，在下面编辑到达该点后要执行的动作。').pack(anchor='w')

        self.node_list = tk.Listbox(tab, width=44, height=8, exportselection=False)
        self.node_list.pack(fill=tk.X, pady=(4, 2))
        self.node_list.bind('<<ListboxSelect>>', self._on_node_select)

        self.node_info = tk.StringVar(value='')
        ttk.Label(tab, textvariable=self.node_info, foreground=C_PATH,
                  wraplength=340).pack(anchor='w')

        ttk.Label(tab, text='该节点的动作（从上到下）：',
                  font=('', 10, 'bold')).pack(anchor='w', pady=(4, 0))
        self.node_action_list = tk.Listbox(tab, width=44, height=9,
                                           selectmode=tk.EXTENDED,
                                           exportselection=False)
        self.node_action_list.pack(fill=tk.BOTH, expand=True, pady=(2, 2))

        self.node_editor = self._make_action_editor(
            tab, self.node_action_list, self._node_actions, self._node_changed, width=42)

        row = ttk.Frame(tab)
        row.pack(fill=tk.X, pady=(3, 0))
        ttk.Button(row, text='保存', command=lambda: self._save_nodes()).pack(side=tk.LEFT, padx=2)
        ttk.Button(row, text='导入', command=self._import_nodes).pack(side=tk.LEFT, padx=2)
        ttk.Button(row, text='导出', command=self._export_nodes).pack(side=tk.LEFT, padx=2)
        ttk.Button(row, text='用当前序列填充', command=self._copy_seq_to_node).pack(
            side=tk.LEFT, padx=2)
        ttk.Button(row, text='预览完整序列', command=self._preview_mission_sequence).pack(
            side=tk.LEFT, padx=2)

        self._reload_node_list()
        if self.nodes:
            self.node_list.selection_set(0)
            self._on_node_select()

    def _reload_node_list(self):
        self.node_list.delete(0, tk.END)
        for i, n in enumerate(self.nodes):
            self.node_list.insert(tk.END, n.get('name') or f'{i + 1}. {n.get("route", "?")}')

    def _node_actions(self):
        if not self.nodes:
            return []
        self.node_sel = max(0, min(self.node_sel, len(self.nodes) - 1))
        return self.nodes[self.node_sel]['actions']

    def _node_changed(self):
        self._nodes_dirty = True
        self._save_nodes()
        self._update_node_info()

    def _on_node_select(self, _event=None):
        sel = self.node_list.curselection()
        if not sel:
            return
        self.node_sel = sel[0]
        self._reload_actions(self.node_action_list, self._node_actions())
        self._update_node_info()

    def _update_node_info(self):
        if not self.nodes:
            self.node_info.set('还没有节点')
            return
        n = self.nodes[self.node_sel]
        route = n.get('route', '')
        pt = None
        x, y = n.get('x'), n.get('y')
        if isinstance(x, (int, float)) and isinstance(y, (int, float)):
            pt = (float(x) * 1000.0, float(y) * 1000.0)
        else:
            try:
                pt = self.field.resolve_waypoint(route)
            except Exception:  # noqa: BLE001
                pt = None
        where = f'场地 ({pt[0]:.0f}, {pt[1]:.0f})mm' if pt else '路线里解析不到坐标'
        self.node_info.set(
            f'第 {self.node_sel + 1}/{len(self.nodes)} 点 · 路线点「{route}」· {where} · '
            f'{len(n.get("actions", []))} 条动作')

    def _open_node_coords(self):
        """直接输入九节点坐标（场地系，米）。清空 = 回到路线名解析。"""
        win = tk.Toplevel(self.root)
        win.title('九节点坐标（场地系，米）')
        win.transient(self.root)
        ttk.Label(win, foreground='#6b6b6b',
                  text='x 向 +x（视觉向左），y 向 +y（视觉向下）；'
                       '清空 x/y = 回到路线名解析。').grid(
            row=0, column=0, columnspan=3, sticky='w', padx=8, pady=6)
        ttk.Label(win, text='节点').grid(row=1, column=0, sticky='w', padx=8)
        ttk.Label(win, text='x (m)').grid(row=1, column=1)
        ttk.Label(win, text='y (m)').grid(row=1, column=2)
        pts = self._node_points()
        rows = []
        for i, n in enumerate(self.nodes):
            route = str(n.get('route', ''))
            pt = pts[i] if i < len(pts) else None
            xv = f'{pt[0] / 1000.0:.3f}' if pt else ''
            yv = f'{pt[1] / 1000.0:.3f}' if pt else ''
            ttk.Label(win, text=f'{i + 1}. {route}').grid(
                row=2 + i, column=0, sticky='w', padx=8, pady=1)
            ex = ttk.Entry(win, width=9)
            ex.insert(0, xv)
            ex.grid(row=2 + i, column=1, padx=2, pady=1)
            ey = ttk.Entry(win, width=9)
            ey.insert(0, yv)
            ey.grid(row=2 + i, column=2, padx=2, pady=1)
            rows.append((n, ex, ey))

        def apply():
            bad = []
            first = {}
            for n, ex, ey in rows:
                sx, sy = ex.get().strip(), ey.get().strip()
                if not sx and not sy:
                    n.pop('x', None)
                    n.pop('y', None)
                    continue
                try:
                    x, y = float(sx), float(sy)
                except ValueError:
                    bad.append(str(n.get('route', '?')))
                    continue
                if not (0.0 <= x <= self.field.W / 1000.0
                        and 0.0 <= y <= self.field.H / 1000.0):
                    bad.append(f'{n.get("route", "?")}(超范围)')
                    continue
                n['x'] = x
                n['y'] = y
                route = str(n.get('route', '')).strip()
                if route and route not in first:
                    first[route] = (x, y)
            # 让地图上的工位 approach 点跟着九节点走（同名路线取第一次出现的点）。
            # 第二次出现的同名路线保留自己的节点覆盖，地图上会额外画节点编号。
            for route, (xm, ym) in first.items():
                for z in self.cfg.get('work_zones', []) or []:
                    if z.get('name') == route:
                        z['approach'] = [xm * 1000.0, ym * 1000.0]
                        break
                for z in self.field.work_zones:
                    if z['name'] == route:
                        z['approach'] = (xm * 1000.0, ym * 1000.0)
                        break
            self._save_cfg()
            self._save_nodes()
            self.mission_legs = []
            self._update_node_info()
            try:
                self.plan_mission()
            except Exception:  # noqa: BLE001
                pass
            self._set_status(
                '九节点坐标已保存（场地系 m），工位 approach 已同步'
                + (f'；这些没填好/超范围：{"、".join(bad)}' if bad else '')
                + '；已重新规划，看地图和动作序列')
            win.destroy()

        def clear_all():
            for _n, ex, ey in rows:
                ex.delete(0, tk.END)
                ey.delete(0, tk.END)

        ttk.Button(win, text='清空全部', command=clear_all).grid(
            row=2 + len(rows), column=0, pady=6)
        ttk.Button(win, text='应用并保存', command=apply).grid(
            row=2 + len(rows), column=1, columnspan=2, sticky='ew', pady=6)

    def _copy_seq_to_node(self):
        if not self.nodes:
            return
        if not messagebox.askyesno('覆盖节点动作',
                                   f'把【动作序列】页的 {len(self.commands)} 条复制到'
                                   f'第 {self.node_sel + 1} 点？会覆盖该节点现有动作。'):
            return
        self.nodes[self.node_sel]['actions'] = [dict(c) for c in self.commands]
        self._reload_actions(self.node_action_list, self._node_actions())
        self._node_changed()

    def _import_nodes(self):
        path = filedialog.askopenfilename(filetypes=[('JSON 文件', '*.json')])
        if not path:
            return
        try:
            with open(path, 'r', encoding='utf-8') as f:
                data = json.load(f)
            nodes = data.get('nodes') if isinstance(data, dict) else data
            if not isinstance(nodes, list) or not nodes:
                raise ValueError('文件里没有节点')
            for i, n in enumerate(nodes):
                n.setdefault('name', f'{i + 1}. {n.get("route", "?")}')
                n.setdefault('route', '')
                n['actions'] = n.get('actions') if isinstance(n.get('actions'), list) else []
            self.nodes = nodes
            self.node_sel = 0
            self._reload_node_list()
            self.node_list.selection_set(0)
            self._on_node_select()
            self._save_nodes()
            self._set_status(f'已导入 {len(nodes)} 个节点')
        except Exception as e:  # noqa: BLE001
            messagebox.showerror('导入失败', str(e))

    def _export_nodes(self):
        path = filedialog.asksaveasfilename(defaultextension='.json',
                                            filetypes=[('JSON 文件', '*.json')])
        if not path:
            return
        try:
            with open(path, 'w', encoding='utf-8') as f:
                json.dump({'nodes': self.nodes}, f, ensure_ascii=False, indent=2)
            messagebox.showinfo('导出成功', f'已保存到\n{path}')
        except Exception as e:  # noqa: BLE001
            messagebox.showerror('导出失败', str(e))

    # ---------- 页签 4：PID 调参 ----------

    def _build_tune_tab(self):
        tab = self._scrollable_tab('PID 调参')

        ttk.Label(tab, text='整车参数在线调整（拖动即下发，不用烧录）',
                  font=('', 11, 'bold')).pack(anchor='w')
        ttk.Label(tab, foreground='#666', wraplength=310,
                  text='波形显示在右边，可切换位置环 / 转向环 / 云台环。').pack(anchor='w')

        self._tune_applying = True
        for title, keys in TUNE_GROUPS:
            box = ttk.LabelFrame(tab, text=title, padding=3)
            box.pack(fill=tk.X, pady=3)
            for key in keys:
                spec = next(s for s in TUNE_PARAMS if s[1] == key)
                pid, _k, label, vmin, vmax, step, default, is_int = spec
                val = self.tune.get(key, float(default))
                row = ttk.Frame(box)
                row.pack(fill=tk.X)
                var = tk.StringVar(value=f'{val:g}')
                scale = tk.Scale(
                    row, from_=vmin, to=vmax, resolution=step, orient=tk.HORIZONTAL,
                    length=240, showvalue=False, label=label, bd=0,
                    highlightthickness=0,
                    command=lambda v, k=key: self._on_tune_slide(k, v))
                scale.set(val)
                scale.pack(side=tk.LEFT, fill=tk.X, expand=True)
                ttk.Label(row, textvariable=var, width=7, anchor='e').pack(
                    side=tk.LEFT, padx=(2, 0))
                self._tune_scales[key] = (scale, var, is_int)
        self._tune_applying = False

        row = ttk.Frame(tab)
        row.pack(fill=tk.X, pady=(4, 0))
        ttk.Button(row, text='全部下发', command=self._send_all_tune).pack(side=tk.LEFT, padx=2)
        ttk.Button(row, text='恢复默认', command=self._restore_tune_defaults).pack(
            side=tk.LEFT, padx=2)

        ttk.Label(tab, textvariable=self.tune_status, foreground='#7a4fbf',
                  wraplength=310).pack(anchor='w', pady=(3, 0))

        # ---------- 视觉跟踪 PID（color_pick 用，改完下次运行生效） ----------
        track_box = ttk.LabelFrame(tab, text='视觉跟踪 PID（color_pick 用）', padding=4)
        track_box.pack(fill=tk.X, pady=(6, 3))
        ttk.Label(track_box, foreground='#666', wraplength=310,
                  text='云台"跟物料"的速度环 PID，存在树莓派 '
                       'vision/config/track_pid.json，不走 407 调参通道。'
                       '执行 track_debug 时拖动即生效（1 秒内），别的指令拖完下次生效。'
                  ).pack(anchor='w')

        self._track_applying = True
        for title, keys in TRACK_GROUPS:
            grp = ttk.LabelFrame(track_box, text=title, padding=2)
            grp.pack(fill=tk.X, pady=2)
            for key in keys:
                spec = next(s for s in TRACK_PARAMS if s[0] == key)
                _k, label, vmin, vmax, step, default, is_int = spec
                val = self.track_tune.get(key, float(default))
                row = ttk.Frame(grp)
                row.pack(fill=tk.X)
                var = tk.StringVar(value=f'{val:g}')
                scale = tk.Scale(
                    row, from_=vmin, to=vmax, resolution=step, orient=tk.HORIZONTAL,
                    length=220, showvalue=False, label=label, bd=0,
                    highlightthickness=0,
                    command=lambda v, k=key: self._on_track_slide(k, v))
                scale.set(val)
                scale.pack(side=tk.LEFT, fill=tk.X, expand=True)
                ttk.Label(row, textvariable=var, width=7, anchor='e').pack(
                    side=tk.LEFT, padx=(2, 0))
                self.track_scales[key] = (scale, var, is_int)
        self._track_applying = False

        track_row = ttk.Frame(track_box)
        track_row.pack(fill=tk.X, pady=(3, 0))
        ttk.Button(track_row, text='恢复跟踪默认',
                   command=self._restore_track_defaults).pack(side=tk.LEFT)
        ttk.Label(track_box, textvariable=self.track_status, foreground='#2e7d32',
                  wraplength=310).pack(anchor='w')

        # ---------- 视觉对环 PID（vision_put 用，和上面的跟踪环互不影响） ----------
        put_box = ttk.LabelFrame(tab, text='视觉对环 PID（vision_put 用）', padding=4)
        put_box.pack(fill=tk.X, pady=(6, 3))
        ttk.Label(put_box, foreground='#666', wraplength=310,
                  text='盲放后把圆环圆心推到固定像素的速度环，存在树莓派 '
                       'vision/config/vision_put.json。和上面的物料跟踪 PID 是两套'
                       '参数，改这里不影响 color_pick。拖完下次 vision_put 生效。'
                       '「中间区域」左右/上下分别裁掉，保留中间一条；'
                       '默认左右各裁 0.175（中间 65% 宽），上下不裁（整幅高）。'
                       '四个比例都设 0 = 不裁（全画面）。'
                  ).pack(anchor='w')

        self._put_applying = True
        for title, keys in PUT_GROUPS:
            grp = ttk.LabelFrame(put_box, text=title, padding=2)
            grp.pack(fill=tk.X, pady=2)
            for key in keys:
                spec = next(s for s in PUT_PARAMS if s[0] == key)
                _k, label, vmin, vmax, step, default, is_int = spec
                val = self.put_tune.get(key, float(default))
                row = ttk.Frame(grp)
                row.pack(fill=tk.X)
                var = tk.StringVar(value=f'{val:g}')
                scale = tk.Scale(
                    row, from_=vmin, to=vmax, resolution=step, orient=tk.HORIZONTAL,
                    length=220, showvalue=False, label=label, bd=0,
                    highlightthickness=0,
                    command=lambda v, k=key: self._on_put_slide(k, v))
                scale.set(val)
                scale.pack(side=tk.LEFT, fill=tk.X, expand=True)
                ttk.Label(row, textvariable=var, width=7, anchor='e').pack(
                    side=tk.LEFT, padx=(2, 0))
                self.put_scales[key] = (scale, var, is_int)
        self._put_applying = False

        put_row = ttk.Frame(put_box)
        put_row.pack(fill=tk.X, pady=(3, 0))
        ttk.Button(put_row, text='恢复对环默认',
                   command=self._restore_put_defaults).pack(side=tk.LEFT)
        ttk.Label(put_box, textvariable=self.put_status, foreground='#2e7d32',
                  wraplength=310).pack(anchor='w')

        # ---------- 视觉矫正参数（calibrate 用，和上面两个云台环互不影响） ----------
        cal_box = ttk.LabelFrame(tab, text='视觉矫正 PID（calibrate 用）', padding=4)
        cal_box.pack(fill=tk.X, pady=(6, 3))
        ttk.Label(cal_box, foreground='#666', wraplength=310,
                  text='圆环工位对位的底盘 PID / 滞环 / 收敛参数，存在树莓派 '
                       'vision/config/calibrate.json。控制的是底盘 /cmd_pose，'
                       '和上面两个云台速度环是两套参数。改完下次 calibrate 生效。'
                       '位置/航向环 Kp 直接跟随 F407 调参页（/tune_state），'
                       '这里不再重复调。'
                  ).pack(anchor='w')

        self._cal_applying = True
        for title, keys in CAL_GROUPS:
            grp = ttk.LabelFrame(cal_box, text=title, padding=2)
            grp.pack(fill=tk.X, pady=2)
            for key in keys:
                spec = next(s for s in CAL_PARAMS if s[0] == key)
                _k, label, vmin, vmax, step, default, is_int = spec
                val = self.cal_tune.get(key, float(default))
                row = ttk.Frame(grp)
                row.pack(fill=tk.X)
                var = tk.StringVar(value=f'{val:g}')
                scale = tk.Scale(
                    row, from_=vmin, to=vmax, resolution=step, orient=tk.HORIZONTAL,
                    length=220, showvalue=False, label=label, bd=0,
                    highlightthickness=0,
                    command=lambda v, k=key: self._on_cal_slide(k, v))
                scale.set(val)
                scale.pack(side=tk.LEFT, fill=tk.X, expand=True)
                ttk.Label(row, textvariable=var, width=7, anchor='e').pack(
                    side=tk.LEFT, padx=(2, 0))
                self.cal_scales[key] = (scale, var, is_int)
        self._cal_applying = False

        cal_row = ttk.Frame(cal_box)
        cal_row.pack(fill=tk.X, pady=(3, 0))
        ttk.Button(cal_row, text='恢复矫正默认',
                   command=self._restore_cal_defaults).pack(side=tk.LEFT)
        ttk.Label(cal_box, textvariable=self.cal_status, foreground='#2e7d32',
                  wraplength=310).pack(anchor='w')

        # ---------- 舵机角度（夹爪 / 载物盘） ----------
        servo_box = ttk.LabelFrame(tab, text='舵机角度（夹爪 / 载物盘）', padding=4)
        servo_box.pack(fill=tk.X, pady=(6, 3))
        ttk.Label(servo_box, foreground='#666', wraplength=310,
                  text='拖动即下发 /cmd_servo（0~180°），用来现场找抓取/放置角度。'
                       '动作序列里的 gripper/plate 指令会覆盖这里。').pack(anchor='w')

        self._servo_applying = True
        for key, label, vmin, vmax, step, default in SERVO_PARAMS:
            val = self.servo_vals.get(key, float(default))
            row = ttk.Frame(servo_box)
            row.pack(fill=tk.X)
            var = tk.StringVar(value=f'{val:g}')
            scale = tk.Scale(
                row, from_=vmin, to=vmax, resolution=step, orient=tk.HORIZONTAL,
                length=240, showvalue=False, label=label, bd=0,
                highlightthickness=0,
                command=lambda v, k=key: self._on_servo_slide(k, v))
            scale.set(val)
            scale.pack(side=tk.LEFT, fill=tk.X, expand=True)
            ttk.Label(row, textvariable=var, width=7, anchor='e').pack(
                side=tk.LEFT, padx=(2, 0))
            self.servo_scales[key] = (scale, var)
        self._servo_applying = False

        servo_row = ttk.Frame(servo_box)
        servo_row.pack(fill=tk.X, pady=(3, 0))
        ttk.Button(servo_row, text='下发当前角度',
                   command=self._send_servo_now).pack(side=tk.LEFT)
        ttk.Button(servo_row, text='恢复上电角',
                   command=self._restore_servo_defaults).pack(side=tk.LEFT, padx=4)
        ttk.Label(servo_box, textvariable=self.servo_status, foreground='#2e7d32',
                  wraplength=310).pack(anchor='w')

        # ---------- 云台零点 / 限位 / 松轴 ----------
        cal = ttk.LabelFrame(tab, text='云台零点 / 限位 / 松轴', padding=4)
        cal.pack(fill=tk.X, pady=(6, 3))
        ttk.Label(cal, foreground='#666', wraplength=310,
                  text='上电后把三个轴摆到固定位置 → 点【设为零点】；'
                       '限位相对零点生效，树莓派状态屏示教过的限位会自动同步过来。'
                  ).pack(anchor='w')

        self.gimbal_now_var = tk.StringVar(value='当前：等待 /gimbal_state…')
        ttk.Label(cal, textvariable=self.gimbal_now_var, font=('Consolas', 9),
                  wraplength=310).pack(anchor='w', pady=(2, 3))

        self.gimbal_limit_vars = {}
        self._limits_user_edited = False
        self._limits_pending = None      # 已下发、等 407 回传确认的限位
        for axis, (name, _key) in enumerate(GIMBAL_AXES):
            row = ttk.Frame(cal)
            row.pack(fill=tk.X)
            ttk.Label(row, text=name, width=7).pack(side=tk.LEFT)
            lo_var = tk.StringVar()
            hi_var = tk.StringVar()
            ttk.Label(row, text='min').pack(side=tk.LEFT)
            e_lo = ttk.Entry(row, textvariable=lo_var, width=7)
            e_lo.pack(side=tk.LEFT, padx=(2, 6))
            ttk.Label(row, text='max').pack(side=tk.LEFT)
            e_hi = ttk.Entry(row, textvariable=hi_var, width=7)
            e_hi.pack(side=tk.LEFT)
            for e in (e_lo, e_hi):
                e.bind('<KeyRelease>', lambda _e: self._limits_edited())
            self.gimbal_limit_vars[axis] = (lo_var, hi_var)

        row = ttk.Frame(cal)
        row.pack(fill=tk.X, pady=(4, 2))
        ttk.Button(row, text='设为零点', command=self._gimbal_set_zero).pack(side=tk.LEFT)
        ttk.Button(row, text='下发限位', command=self._send_gimbal_limits).pack(
            side=tk.LEFT, padx=4)
        self.gimbal_release_var = tk.BooleanVar(value=False)
        ttk.Checkbutton(row, text='松轴（可手拨）', variable=self.gimbal_release_var,
                        command=self._toggle_gimbal_release).pack(side=tk.LEFT, padx=(6, 0))
        self.gimbal_cal_status = tk.StringVar(value='')
        ttk.Label(cal, textvariable=self.gimbal_cal_status, foreground='#2e7d32',
                  wraplength=310).pack(anchor='w')

        wf = ttk.LabelFrame(tab, text='右边波形', padding=3)
        wf.pack(fill=tk.X, pady=(4, 0))
        for text, value in (('位置环', 'pos'), ('转向环', 'yaw'),
                            ('云台环', 'gimbal'), ('XY轨迹', 'xy')):
            ttk.Radiobutton(wf, text=text, value=value, variable=self.wave_mode,
                            command=self._redraw_wave).pack(side=tk.LEFT, padx=2)
        self.cb_wave_axis = ttk.Combobox(wf, width=7, state='readonly',
                                         values=['yaw', 'lift', 'extend'])
        self.cb_wave_axis.current(0)
        self.cb_wave_axis.pack(side=tk.LEFT, padx=(6, 0))
        self.cb_wave_axis.bind('<<ComboboxSelected>>',
                               lambda e: self._set_wave_axis())

        self._bind_wheel(tab)

    def _limits_edited(self):
        self._limits_user_edited = True

    def _sync_gimbal_limits(self):
        """把 407 回传的限位和当前位置刷到界面上（用户正在改限位时不覆盖输入框）。"""
        gs = self.node.gimbal_state
        if gs is not None:
            text = '当前：' + '  '.join(
                f'{name} {gs[i]:+.1f}°' for i, (name, _k) in enumerate(GIMBAL_AXES))
            if self.node.gimbal_limits and not all(self.node.gimbal_limits_valid):
                text += '   [有些轴还没示教，限位显示固件默认]'
            self.gimbal_now_var.set(text)
        else:
            self.gimbal_now_var.set('当前：等待 /gimbal_state…')

        # 刚下发的限位要等 407 回传确认，期间保留输入框里的值，
        # 否则会在"旧回传值 ← → 新输入值"之间来回跳 0.5s。
        if self._limits_pending is not None:
            if self._limits_confirmed():
                self._limits_pending = None
                self._limits_user_edited = False
                self.gimbal_cal_status.set('407 已确认限位')
            else:
                return

        if self._limits_user_edited:
            return
        for axis in range(len(GIMBAL_AXES)):
            if axis not in self.node.gimbal_limits:
                continue
            lo, hi = self.node.gimbal_limits[axis]
            lo_var, hi_var = self.gimbal_limit_vars[axis]
            lo_var.set(f'{lo:g}')
            hi_var.set(f'{hi:g}')

    def _limits_confirmed(self):
        """407 回传的限位是否已经等于刚下发的值（按 0.1° 网格比较）。"""
        for axis, (lo, hi) in self._limits_pending.items():
            got = self.node.gimbal_limits.get(axis)
            if got is None:
                return False
            # F407 收到的是 int16 ×0.1°（向零截断），按同一网格比才算"确认"
            want_lo = int(lo * 10.0) / 10.0
            want_hi = int(hi * 10.0) / 10.0
            if abs(got[0] - want_lo) > 0.049 or abs(got[1] - want_hi) > 0.049:
                return False
        return True

    def _parse_gimbal_limits(self):
        limits = {}
        try:
            for axis in range(len(GIMBAL_AXES)):
                lo_var, hi_var = self.gimbal_limit_vars[axis]
                lo = float(lo_var.get())
                hi = float(hi_var.get())
                if lo > hi:
                    lo, hi = hi, lo
                limits[axis] = (lo, hi)
        except (TypeError, ValueError):
            self.gimbal_cal_status.set(
                '限位还不是数字：等 407 回传一次，或手动填 min / max')
            return None
        return limits

    def _send_gimbal_limits(self):
        limits = self._parse_gimbal_limits()
        if limits is None:
            return
        self.node.send_gimbal_limits(limits)
        self._limits_pending = dict(limits)
        self._limits_user_edited = True     # 等回传确认前不要用旧值覆盖输入框
        self.gimbal_cal_status.set('限位已下发，等 407 回传确认…')

    def _gimbal_set_zero(self):
        """把三轴此刻的位置定义成 0 点，然后把当前限位重新下发。"""
        self.node.send_gimbal_zero(0x07)
        self._limits_user_edited = False
        self.gimbal_cal_status.set('已设 0 点，正在重新下发限位…')
        self.root.after(300, self._send_gimbal_limits)

    def _toggle_gimbal_release(self):
        en = bool(self.gimbal_release_var.get())
        if en:
            # 松轴前先整车失能：手拨的时候底盘/其它轴不会突然动
            self.node.send_enable(False)
        self.node.send_gimbal_release(en)
        self.gimbal_cal_status.set(
            '已松轴：可以手拨电机，上面的当前角度会实时变化'
            if en else '已锁轴')

    def _set_wave_axis(self):
        try:
            self.wave_axis.set(max(0, self.cb_wave_axis.current()))
        except Exception:  # noqa: BLE001
            self.wave_axis.set(0)
        self._redraw_wave()

    def _on_tune_slide(self, key, value):
        try:
            fv = float(value)
        except (TypeError, ValueError):
            return
        entry = self._tune_scales.get(key)
        if entry:
            scale, var, is_int = entry
            var.set(f'{fv:.0f}' if is_int else f'{fv:g}')
        self.tune[key] = fv
        if getattr(self, '_tune_applying', False):
            return
        self._tune_dirty.add(key)
        self._tune_pending[key] = fv
        if self._tune_after is None:
            self._tune_after = self.root.after(60, self._flush_tune)

    def _load_tune_profile(self):
        """从上位机目录的 tune_profile.json 恢复上次调参（没有/坏了就用固件默认）。"""
        try:
            with open(TUNE_PROFILE_PATH, 'r', encoding='utf-8') as f:
                data = json.load(f)
            for key in self.tune:
                if key in data:
                    self.tune[key] = float(data[key])
        except Exception:  # noqa: BLE001 - 文件不存在是正常情况
            pass

    def _save_tune_profile(self):
        """把当前滑杆值落盘（debounce 后调用，写文件很便宜）。"""
        try:
            with open(TUNE_PROFILE_PATH, 'w', encoding='utf-8') as f:
                json.dump(self.tune, f, ensure_ascii=False, indent=1)
        except Exception:  # noqa: BLE001
            pass

    def _flush_tune(self):
        self._tune_after = None
        pending, self._tune_pending = self._tune_pending, {}
        for key, value in pending.items():
            self.node.send_tune(self._tune_ids[key], value)
        if pending:
            self.tune_status.set(f'已下发 {len(pending)} 项参数，等待 407 回显…')
            self._save_tune_profile()

    def _send_all_tune(self):
        for key, value in self.tune.items():
            self.node.send_tune(self._tune_ids[key], value)
        self.tune_status.set('已下发全部参数，等待 407 回显…')
        self._save_tune_profile()

    def _apply_robot_tune_profile(self, data: dict):
        """把 Pi 侧权威存档应用到界面。用户这次拖过的键以本地为准，不覆盖。"""
        if not isinstance(data, dict):
            return
        id2key = {pid: key for key, pid in self._tune_ids.items()}
        changed = 0
        self._tune_applying = True
        try:
            for param_id, value in data.items():
                key = id2key.get(int(param_id))
                if key is None or key in self._tune_dirty:
                    continue
                try:
                    fv = float(value)
                except (TypeError, ValueError):
                    continue
                self.tune[key] = fv
                changed += 1
                entry = self._tune_scales.get(key)
                if entry:
                    scale, var, is_int = entry
                    scale.set(fv)
                    var.set(f'{fv:.0f}' if is_int else f'{fv:g}')
        finally:
            self._tune_applying = False
        if data:
            # 不管这次有没有覆盖（可能全被 dirty 挡住），都说明 Pi 有存档，
            # 接下来不需要再拿本机的值去覆盖 Pi。
            self._tune_from_pi = True
        if changed:
            # 本目录的 tune_profile.json 退化为本地缓存：跟着 Pi 的权威值更新，
            # 万一以后只开 GUI（没跑 f407_bridge）也能沿用上一次的调参。
            self._save_tune_profile()
            self.tune_status.set(f'已同步树莓派存档的调参（{changed} 项）')

    def _restore_tune_defaults(self):
        self._tune_applying = True
        try:
            for (pid, key, _label, _lo, _hi, _step, default, is_int) in TUNE_PARAMS:
                self.tune[key] = float(default)
                scale, var, _ = self._tune_scales[key]
                scale.set(default)
                var.set(f'{default:g}')
        finally:
            self._tune_applying = False
        # 恢复默认是有意全量覆盖：标成全 dirty，之后收到的旧存档不能把它拽回去。
        self._tune_dirty.update(self.tune)
        self._send_all_tune()

    def _update_tune_ack(self):
        acks = self.node.tune_ack
        if not acks:
            self.tune_status.set('调参：还没有收到 407 回显（检查串口 / f407_bridge）')
            return
        names = {pid: key for pid, key, *_ in TUNE_PARAMS}
        if self.node.online:
            self.tune_status.set('407 已确认：' + '  '.join(
                f'{names.get(pid, hex(pid))}={val:g}' for pid, val in
                sorted(acks.items())))
        else:
            self.tune_status.set('调参：407 离线（参数值保留在界面上）')

    # ---------- 视觉跟踪 PID（color_pick 速度环，直接读写 JSON） ----------

    def _on_track_slide(self, key, value):
        try:
            fv = float(value)
        except (TypeError, ValueError):
            return
        entry = self.track_scales.get(key)
        if entry:
            scale, var, is_int = entry
            var.set(f'{fv:.0f}' if is_int else f'{fv:g}')
        self.track_tune[key] = fv
        if getattr(self, '_track_applying', False):
            return
        self._track_dirty.add(key)
        if self._track_after is not None:
            try:
                self.root.after_cancel(self._track_after)
            except Exception:  # noqa: BLE001
                pass
        self._track_after = self.root.after(150, self._save_track_profile)

    def _load_track_profile(self):
        """读 vision/config/track_pid.json（color_pick 实际用的跟踪参数）。"""
        try:
            with open(TRACK_PID_PATH, 'r', encoding='utf-8') as f:
                data = json.load(f)
            for key in self.track_tune:
                if key in data:
                    self.track_tune[key] = float(data[key])
        except Exception:  # noqa: BLE001 - 文件不存在是正常情况
            pass

    def _save_track_profile(self):
        """把**这次拖过的**跟踪参数写回 JSON；文件里其它键原样保留。

        只写 dirty 键而不是整个 track_tune：界面上那份是启动时的快照，全量回写会
        把运行中手改/其它程序改的 track_pid.json 覆盖回去（目标像素突然变回旧值
        就是这么来的）。
        """
        self._track_after = None
        data = {}
        try:
            with open(TRACK_PID_PATH, 'r', encoding='utf-8') as f:
                data = json.load(f)
        except Exception:  # noqa: BLE001
            data = {}
        if not self._track_dirty:
            return
        patch = {key: self.track_tune[key]
                 for key in self._track_dirty if key in self.track_tune}
        self._track_dirty.clear()
        data.update(patch)
        try:
            os.makedirs(os.path.dirname(TRACK_PID_PATH), exist_ok=True)
            with open(TRACK_PID_PATH, 'w', encoding='utf-8') as f:
                json.dump(data, f, ensure_ascii=False, indent=2)
            if self.node.push_vision_config('track_pid.json', patch):
                self.track_status.set(
                    '已保存到 vision/config/track_pid.json，并已同步到树莓派'
                    '（track_debug 运行中 1 秒内生效，否则下次 color_pick 生效）')
            else:
                self.track_status.set(
                    '已保存到 vision/config/track_pid.json'
                    '（没发现 vision_node：只保存在本机，确认 run_car.sh 在跑）')
        except Exception as e:  # noqa: BLE001
            self.track_status.set(f'保存失败：{e}')

    def _restore_track_defaults(self):
        self._track_applying = True
        try:
            for key, _label, _lo, _hi, _step, default, _is_int in TRACK_PARAMS:
                self.track_tune[key] = float(default)
                entry = self.track_scales.get(key)
                if entry:
                    scale, var, _ = entry
                    scale.set(default)
                    var.set(f'{default:g}')
        finally:
            self._track_applying = False
        # 恢复默认是有意全量覆盖（包括两个补偿量归 0），标成全 dirty 再存。
        self._track_dirty.update(self.track_tune)
        self._save_track_profile()

    # ---------- 视觉对环 PID（vision_put 速度环，直接读写 JSON） ----------

    def _on_put_slide(self, key, value):
        try:
            fv = float(value)
        except (TypeError, ValueError):
            return
        entry = self.put_scales.get(key)
        if entry:
            scale, var, is_int = entry
            var.set(f'{fv:.0f}' if is_int else f'{fv:g}')
        self.put_tune[key] = fv
        if getattr(self, '_put_applying', False):
            return
        self._put_dirty.add(key)
        if self._put_after is not None:
            try:
                self.root.after_cancel(self._put_after)
            except Exception:  # noqa: BLE001
                pass
        self._put_after = self.root.after(150, self._save_put_profile)

    def _load_put_profile(self):
        """读 vision/config/vision_put.json（vision_put 实际用的对环参数）。"""
        try:
            with open(PUT_PID_PATH, 'r', encoding='utf-8') as f:
                data = json.load(f)
            for key in self.put_tune:
                if key in data:
                    self.put_tune[key] = float(data[key])
        except Exception:  # noqa: BLE001 - 文件不存在是正常情况
            pass

    def _save_put_profile(self):
        """只把这次拖过的键写回 JSON；文件里其它键（含注释键）原样保留。"""
        self._put_after = None
        try:
            with open(PUT_PID_PATH, 'r', encoding='utf-8') as f:
                data = json.load(f)
        except Exception:  # noqa: BLE001
            data = {}
        if not self._put_dirty:
            return
        patch = {key: self.put_tune[key]
                 for key in self._put_dirty if key in self.put_tune}
        self._put_dirty.clear()
        data.update(patch)
        try:
            os.makedirs(os.path.dirname(PUT_PID_PATH), exist_ok=True)
            with open(PUT_PID_PATH, 'w', encoding='utf-8') as f:
                json.dump(data, f, ensure_ascii=False, indent=2)
            if self.node.push_vision_config('vision_put.json', patch):
                self.put_status.set(
                    '已保存到 vision/config/vision_put.json，并已同步到树莓派'
                    '（下次 vision_put 生效）')
            else:
                self.put_status.set(
                    '已保存到 vision/config/vision_put.json'
                    '（没发现 vision_node：只保存在本机，确认 run_car.sh 在跑）')
        except Exception as e:  # noqa: BLE001
            self.put_status.set(f'保存失败：{e}')

    def _restore_put_defaults(self):
        self._put_applying = True
        try:
            for key, _label, _lo, _hi, _step, default, _is_int in PUT_PARAMS:
                self.put_tune[key] = float(default)
                entry = self.put_scales.get(key)
                if entry:
                    scale, var, _ = entry
                    scale.set(default)
                    var.set(f'{default:g}')
        finally:
            self._put_applying = False
        # 恢复默认是有意全量覆盖，标成全 dirty 再存。
        self._put_dirty.update(self.put_tune)
        self._save_put_profile()

    # ---------- 视觉矫正参数（calibrate 用，直接读写 JSON） ----------

    def _on_cal_slide(self, key, value):
        try:
            fv = float(value)
        except (TypeError, ValueError):
            return
        entry = self.cal_scales.get(key)
        if entry:
            scale, var, is_int = entry
            var.set(f'{fv:.0f}' if is_int else f'{fv:g}')
        self.cal_tune[key] = fv
        if getattr(self, '_cal_applying', False):
            return
        self._cal_dirty.add(key)
        if self._cal_after is not None:
            try:
                self.root.after_cancel(self._cal_after)
            except Exception:  # noqa: BLE001
                pass
        self._cal_after = self.root.after(150, self._save_cal_profile)

    def _load_cal_profile(self):
        """读 vision/config/calibrate.json（calibrate 实际用的对位参数）。"""
        try:
            with open(CAL_PID_PATH, 'r', encoding='utf-8') as f:
                data = json.load(f)
            for key in self.cal_tune:
                if key in data:
                    self.cal_tune[key] = float(data[key])
        except Exception:  # noqa: BLE001 - 文件不存在是正常情况
            pass

    def _save_cal_profile(self):
        """只把这次拖过的键写回 JSON；文件里其它键（注释、align_yaw_deg）原样保留。"""
        self._cal_after = None
        try:
            with open(CAL_PID_PATH, 'r', encoding='utf-8') as f:
                data = json.load(f)
        except Exception:  # noqa: BLE001
            data = {}
        if not self._cal_dirty:
            return
        patch = {key: self.cal_tune[key]
                 for key in self._cal_dirty if key in self.cal_tune}
        self._cal_dirty.clear()
        data.update(patch)
        try:
            os.makedirs(os.path.dirname(CAL_PID_PATH), exist_ok=True)
            with open(CAL_PID_PATH, 'w', encoding='utf-8') as f:
                json.dump(data, f, ensure_ascii=False, indent=2)
            if self.node.push_vision_config('calibrate.json', patch):
                self.cal_status.set(
                    '已保存到 vision/config/calibrate.json，并已同步到树莓派'
                    '（下次 calibrate 生效）')
            else:
                self.cal_status.set(
                    '已保存到 vision/config/calibrate.json'
                    '（没发现 vision_node：只保存在本机，确认 run_car.sh 在跑）')
        except Exception as e:  # noqa: BLE001
            self.cal_status.set(f'保存失败：{e}')

    def _restore_cal_defaults(self):
        self._cal_applying = True
        try:
            for key, _label, _lo, _hi, _step, default, _is_int in CAL_PARAMS:
                self.cal_tune[key] = float(default)
                entry = self.cal_scales.get(key)
                if entry:
                    scale, var, _ = entry
                    scale.set(default)
                    var.set(f'{default:g}')
        finally:
            self._cal_applying = False
        # 恢复默认是有意全量覆盖，标成全 dirty 再存。
        self._cal_dirty.update(self.cal_tune)
        self._save_cal_profile()

    # ---------- 视觉参数同步（PC 上位机远程调参） ----------

    # 文件名 -> (tune dict, scales dict, applying flag, dirty set, status var)
    _VISION_CFG_TARGETS = {
        'track_pid.json': ('track_tune', 'track_scales', '_track_applying',
                           '_track_dirty', 'track_status'),
        'vision_put.json': ('put_tune', 'put_scales', '_put_applying',
                            '_put_dirty', 'put_status'),
        'calibrate.json': ('cal_tune', 'cal_scales', '_cal_applying',
                           '_cal_dirty', 'cal_status'),
    }

    def _apply_robot_vision_config(self, name, data):
        """把 vision_node 回传的 Pi 端真实参数应用到界面。

        只覆盖用户这次没有拖过的键：拖过的键以本地为准（补丁马上发给 Pi）。
        """
        target = self._VISION_CFG_TARGETS.get(name)
        if not target or not isinstance(data, dict):
            return
        tune_attr, scales_attr, flag_attr, dirty_attr, status_attr = target
        tune = getattr(self, tune_attr, None)
        scales = getattr(self, scales_attr, {})
        dirty = getattr(self, dirty_attr, set())
        if not tune:
            return
        applying = getattr(self, flag_attr, False)
        setattr(self, flag_attr, True)
        changed = 0
        try:
            for key, value in data.items():
                if key not in tune or key in dirty:
                    continue
                try:
                    fv = float(value)
                except (TypeError, ValueError):
                    continue
                tune[key] = fv
                changed += 1
                entry = scales.get(key)
                if entry:
                    scale, var, is_int = entry
                    scale.set(fv)
                    var.set(f'{fv:.0f}' if is_int else f'{fv:g}')
        finally:
            setattr(self, flag_attr, applying)
        if changed:
            status = getattr(self, status_attr, None)
            if status is not None:
                status.set(
                    f'已同步树莓派正在用的 {name}（{changed} 项）；'
                    '拖滑杆会直接写回树莓派')

    # ---------- 舵机角度（夹爪 / 载物盘） ----------

    def _on_servo_slide(self, key, value):
        try:
            fv = float(value)
        except (TypeError, ValueError):
            return
        entry = self.servo_scales.get(key)
        if entry:
            scale, var = entry
            var.set(f'{fv:.0f}')
        self.servo_vals[key] = fv
        if getattr(self, '_servo_applying', False):
            return
        if self._servo_after is not None:
            try:
                self.root.after_cancel(self._servo_after)
            except Exception:  # noqa: BLE001
                pass
        self._servo_after = self.root.after(80, self._send_servo_now)

    def _load_servo_profile(self):
        try:
            with open(SERVO_PROFILE_PATH, 'r', encoding='utf-8') as f:
                data = json.load(f)
            for key in self.servo_vals:
                if key in data:
                    self.servo_vals[key] = float(data[key])
        except Exception:  # noqa: BLE001 - 文件不存在是正常情况
            pass

    def _save_servo_profile(self):
        try:
            with open(SERVO_PROFILE_PATH, 'w', encoding='utf-8') as f:
                json.dump(self.servo_vals, f, ensure_ascii=False, indent=2)
        except Exception:  # noqa: BLE001
            pass

    def _send_servo_now(self):
        self._servo_after = None
        g = float(self.servo_vals.get('gripper', 100.0))
        p = float(self.servo_vals.get('plate', 180.0))
        self.node.send_servo(g, p)
        self._save_servo_profile()
        self.servo_status.set(f'已下发：夹爪 {g:.0f}° / 载物盘 {p:.0f}°')

    def _restore_servo_defaults(self):
        self._servo_applying = True
        try:
            for key, _label, _lo, _hi, _step, default in SERVO_PARAMS:
                self.servo_vals[key] = float(default)
                entry = self.servo_scales.get(key)
                if entry:
                    scale, var = entry
                    scale.set(default)
                    var.set(f'{default:g}')
        finally:
            self._servo_applying = False
        self._send_servo_now()

    # ---------- 右侧波形面板 ----------

    def _build_wave_panel(self):
        top = ttk.Frame(self.wave_frame, padding=(8, 4))
        top.pack(fill=tk.X)
        ttk.Label(top, text='波形：', font=('', 10, 'bold')).pack(side=tk.LEFT)
        ttk.Label(top, foreground='#666',
                  text='虚线=目标值（/cmd_pose、/cmd_gimbal）  实线=实际值（/odom、/gimbal_state）'
                  ).pack(side=tk.LEFT)
        self.wave_info = tk.StringVar(value='等待数据…')
        ttk.Label(self.wave_frame, textvariable=self.wave_info, anchor='w',
                  foreground='#444').pack(side=tk.BOTTOM, fill=tk.X, padx=8, pady=(0, 4))
        self.wave_canvas = tk.Canvas(self.wave_frame, bg=C_BG, highlightthickness=0)
        self.wave_canvas.pack(fill=tk.BOTH, expand=True, padx=8, pady=(2, 2))
        self.wave_canvas.bind('<Configure>', lambda e: self._redraw_wave())

    # ---------- 波形采样 / 绘制 ----------

    def _sample_wave(self):
        """10Hz 采样：目标来自 planner 下发的话题，实际来自 F407 回传。"""
        o = self.node.odom
        t = self.node.pose_target
        if o is not None and t is not None:
            self.wave_pos.append((t[0], t[1], o[0], o[1]))
            # 航向角显示成度；目标/实际可能跨 ±180°，这里各自取原值，
            # 波形上出现"跳一圈"说明确实绕过了 ±180°，不是画错。
            self.wave_yaw.append((math.degrees(t[2]), math.degrees(o[2])))
        gt = self.node.gimbal_target
        gs = self.node.gimbal_state
        if gt is not None and gs is not None:
            self.wave_gimbal.append(tuple(gt) + tuple(gs))
        self._update_wave_info()

    def _update_wave_info(self):
        mode = self.wave_mode.get()
        if mode == 'pos':
            if self.wave_pos:
                tx, ty, ax, ay = self.wave_pos[-1]
                self.wave_info.set(
                    f'位置环   目标 ({tx:+.3f}, {ty:+.3f}) m   实际 ({ax:+.3f}, {ay:+.3f}) m'
                    f'   误差 {math.hypot(tx - ax, ty - ay) * 1000:.0f} mm')
            else:
                self.wave_info.set('位置环：等待 /cmd_pose 与 /odom…')
        elif mode == 'yaw':
            if self.wave_yaw:
                ty, ay = self.wave_yaw[-1]
                self.wave_info.set(
                    f'转向环   目标 {ty:+.1f}°   实际 {ay:+.1f}°   '
                    f'误差 {wrap_deg(ty - ay):+.1f}°')
            else:
                self.wave_info.set('转向环：等待 /cmd_pose 与 /odom…')
        elif mode == 'xy':
            if self.wave_pos:
                tx, ty, ax, ay = self.wave_pos[-1]
                self.wave_info.set(
                    f'XY 轨迹   目标 ({tx:+.3f}, {ty:+.3f}) m   '
                    f'实际 ({ax:+.3f}, {ay:+.3f}) m   '
                    f'误差 {math.hypot(tx - ax, ty - ay) * 1000:.0f} mm   '
                    f'窗口 {len(self.wave_pos) / 10:.0f}s')
            else:
                self.wave_info.set('XY 轨迹：等待 /cmd_pose 与 /odom…')
        else:
            axis = self.wave_axis.get()
            names = ('yaw', 'lift', 'extend')
            if self.wave_gimbal:
                s = self.wave_gimbal[-1]
                self.wave_info.set(
                    f'云台环 {names[axis]}   目标 {s[axis]:+.1f}°   '
                    f'实际 {s[3 + axis]:+.1f}°   误差 {s[axis] - s[3 + axis]:+.1f}°')
            else:
                self.wave_info.set('云台环：等待 /cmd_gimbal 与 /gimbal_state…')

    def _redraw_wave(self):
        c = getattr(self, 'wave_canvas', None)
        if c is None or not c.winfo_ismapped():
            return
        c.delete('all')
        w, h = c.winfo_width(), c.winfo_height()
        if w < 40 or h < 40:
            return
        mode = self.wave_mode.get()
        if mode == 'xy':
            self._draw_wave_xy(c, w, h)
            self._update_wave_info()
            return
        if mode == 'pos':
            panels = [
                ('X 位置 (m)', self.wave_pos, 0, 2, '#1f6fd6'),
                ('Y 位置 (m)', self.wave_pos, 1, 3, '#d62728'),
            ]
        elif mode == 'yaw':
            panels = [('航向 (deg)', self.wave_yaw, 0, 1, '#8e24aa')]
        else:
            axis = self.wave_axis.get()
            names = ('yaw', 'lift', 'extend')
            panels = [(f'云台 {names[axis]} (deg)', self.wave_gimbal,
                       axis, 3 + axis, '#008c50')]
        self._draw_wave_panels(c, w, h, panels)
        self._update_wave_info()

    def _draw_wave_xy(self, c, w, h):
        """XY 轨迹视图：目标与实际在里程计平面上的轨迹（x/y 等比例，不拉伸）。

        实线=实际轨迹，灰色虚线=目标轨迹（阶梯形状是目标逐步下发的自然结果），
        黑十字=当前目标点，红圈=当前实际位置。
        """
        if not self.wave_pos:
            c.create_text(w / 2, h / 2, text='等待数据…', fill='#aaa')
            return
        # 里程计系 → 场地朝向（只旋转：odom = R(-dq)·field，所以显示时用 R(+dq)
        # 转回来；平移差无关紧要，视图自动取包围盒）。这样轨迹图和左边地图页
        # 永远同向；当前校准 dq=180° 时就是整个图像旋转 180°。
        dq = 0.0
        if self.odom_start[2] is not None:
            dq = math.radians(self.robot_start[2] - self.odom_start[2])
        cd, sd = math.cos(dq), math.sin(dq)
        pts = [(cd * p[0] - sd * p[1], sd * p[0] + cd * p[1],
                cd * p[2] - sd * p[3], sd * p[2] + cd * p[3])
               for p in self.wave_pos]
        left, right, top, bottom = 54, 10, 16, 22
        xs, ys = [], []
        for t in pts:
            xs.extend((t[0], t[2]))     # 目标x、实际x
            ys.extend((t[1], t[3]))     # 目标y、实际y
        x0, x1 = min(xs), max(xs)
        y0, y1 = min(ys), max(ys)
        if x1 - x0 < 0.2:
            x0 -= 0.5
            x1 += 0.5
        if y1 - y0 < 0.2:
            y0 -= 0.5
            y1 += 0.5
        x0 -= (x1 - x0) * 0.1
        x1 += (x1 - x0) * 0.1
        y0 -= (y1 - y0) * 0.1
        y1 += (y1 - y0) * 0.1
        # x/y 用同一个比例尺，弧线/直线才是真实形状（不等比例会掩盖跑偏）
        scale = min((w - left - right) / (x1 - x0), (h - top - bottom) / (y1 - y0))
        ox = left + (w - left - right - (x1 - x0) * scale) / 2.0
        oy = top + (h - top - bottom - (y1 - y0) * scale) / 2.0

        def px(x):
            return ox + (x - x0) * scale

        def py(y):
            return oy + (y1 - y) * scale

        c.create_rectangle(px(x0), py(y1), px(x1), py(y0), outline='#dcdcdc')
        c.create_text(left + 4, top - 4, anchor='w', fill='#444',
                      font=('', 9, 'bold'),
                      text='XY 轨迹 (m，场地朝向)   实线=实际   虚线=目标')
        for k in range(5):
            gx = x0 + (x1 - x0) * k / 4.0
            gy = y0 + (y1 - y0) * k / 4.0
            c.create_line(px(gx), py(y0), px(gx), py(y1), fill='#f0f0f0')
            c.create_line(px(x0), py(gy), px(x1), py(gy), fill='#f0f0f0')
            c.create_text(px(gx), py(y0) + 12, fill='#999',
                          font=('Consolas', 8), text=f'{gx:.2f}')
            c.create_text(px(x0) - 5, py(gy), anchor='e', fill='#999',
                          font=('Consolas', 8), text=f'{gy:.2f}')

        tgt = [v for p in pts for v in (px(p[0]), py(p[1]))]
        act = [v for p in pts for v in (px(p[2]), py(p[3]))]
        if len(tgt) >= 4:
            c.create_line(*tgt, fill='#999999', width=1, dash=(4, 3))
        if len(act) >= 4:
            c.create_line(*act, fill='#1f6fd6', width=2)

        lx, ly = px(pts[-1][0]), py(pts[-1][1])
        c.create_line(lx - 7, ly, lx + 7, ly, fill='#333333', width=2)
        c.create_line(lx, ly - 7, lx, ly + 7, fill='#333333', width=2)
        c.create_text(lx + 10, ly - 10, anchor='w', fill='#333', font=('', 8),
                      text='目标')
        ax_, ay_ = px(pts[-1][2]), py(pts[-1][3])
        c.create_oval(ax_ - 4, ay_ - 4, ax_ + 4, ay_ + 4, outline='#d62728', width=2)
        c.create_text(ax_ + 10, ay_ + 6, anchor='w', fill='#d62728', font=('', 8),
                      text='实际')
        # 0.5m 比例尺
        bar = 0.5 * scale
        bx, by = px(x1) - bar - 10, py(y0) - 10
        c.create_line(bx, by, bx + bar, by, fill='#555555', width=2)
        c.create_text(bx + bar / 2, by - 8, fill='#555', font=('', 8), text='0.5m')

    def _draw_wave_panels(self, c, w, h, panels):
        """每个 panel = (标题, 序列, 目标下标, 实际下标, 实际颜色)。"""
        left, right, top, bottom = 54, 10, 10, 8
        gap = 14
        n = len(panels)
        ph = (h - top - bottom - gap * (n - 1)) / n
        for pi, (title, series, ti, ai, color) in enumerate(panels):
            y0 = top + pi * (ph + gap)
            y1 = y0 + ph
            c.create_rectangle(left, y0, w - right, y1, outline='#dcdcdc')
            c.create_text(left + 6, y0 + 10, anchor='w', fill='#444',
                          font=('', 9, 'bold'), text=title)
            c.create_line(w - right - 96, y0 + 10, w - right - 74, y0 + 10,
                          fill='#999', width=2, dash=(4, 3))
            c.create_text(w - right - 70, y0 + 10, anchor='w', fill='#888',
                          font=('', 8), text='目标')
            c.create_line(w - right - 40, y0 + 10, w - right - 18, y0 + 10,
                          fill=color, width=2)
            c.create_text(w - right - 14, y0 + 10, anchor='w', fill='#888',
                          font=('', 8), text='实际')
            if not series:
                c.create_text((left + w - right) / 2, (y0 + y1) / 2,
                              text='等待数据…', fill='#aaa')
                continue
            vals = []
            for s in series:
                vals.extend((s[ti], s[ai]))
            lo, hi = min(vals), max(vals)
            if hi - lo < 1e-6:
                pad = max(abs(hi) * 0.1, 1.0)
            else:
                pad = (hi - lo) * 0.15
            lo -= pad
            hi += pad
            span = max(hi - lo, 1e-9)
            npts = len(series)
            xspan = max(npts - 1, 1)

            def px(i):
                return left + (i / xspan) * (w - left - right)

            def py(v):
                return y1 - (v - lo) / span * (y1 - y0)

            for k in range(5):
                v = lo + (hi - lo) * k / 4.0
                y = py(v)
                if y0 + 1 < y < y1 - 1:
                    c.create_line(left, y, w - right, y, fill='#f0f0f0')
                c.create_text(left - 5, y, anchor='e', fill='#999',
                              font=('Consolas', 8), text=f'{v:.2f}')
            for sel, col, dash in ((ti, '#999', (4, 3)), (ai, color, None)):
                pts = []
                for i, s in enumerate(series):
                    pts.extend((px(i), py(s[sel])))
                if len(pts) >= 4:
                    c.create_line(*pts, fill=col, width=2, dash=dash)
                elif len(pts) == 2:
                    c.create_oval(pts[0] - 3, pts[1] - 3, pts[0] + 3, pts[1] + 3,
                                  fill=col, outline='')

    # ---------- 页签切换 / 底部执行 ----------

    def _current_tab_title(self):
        try:
            return self.nb.tab(self.nb.select(), 'text')
        except Exception:  # noqa: BLE001
            return ''

    def _on_tab_changed(self):
        title = self._current_tab_title()
        if title == 'PID 调参':
            self.map_frame.pack_forget()
            if not self.wave_frame.winfo_ismapped():
                self.wave_frame.pack(fill=tk.BOTH, expand=True)
            self._redraw_wave()
            self.exec_hint.set('执行：把当前全部调参值重新下发到 407')
        else:
            self.wave_frame.pack_forget()
            if not self.map_frame.winfo_ismapped():
                self.map_frame.pack(fill=tk.BOTH, expand=True)
            if title == '节点动作序列':
                self.exec_hint.set('执行：九点任务（依次经过 9 个点，每点跑自己的动作）')
            elif title == '雷达 / 地图':
                self.exec_hint.set('执行：刚规划的单点路径，或规划好的九点全程')
            else:
                self.exec_hint.set('执行：动作序列（当前页签整段）')
        self._redraw()

    def execute_current(self):
        title = self._current_tab_title()
        if title == '节点动作序列':
            self.execute_mission()
        elif title == '雷达 / 地图':
            if (self._last_plan_kind == 'single' and self.plan
                    and self.plan.get('path_world')):
                self.navigate_plan()
            elif self.mission_legs:
                self.execute_mission()      # 依次走九个节点，并执行节点动作
            elif self.plan and self.plan.get('path_world'):
                self.navigate_plan()
            else:
                self._set_status('还没有规划路径：点地图或【③ 规划到目标】，'
                                 '或点【规划全程】走九点路线')
        elif title == 'PID 调参':
            self._send_all_tune()
        else:
            self.run_all()

    # ---------- 页签 2：雷达 / 地图 ----------

    def _scrollable_tab(self, title):
        """左栏页签内容比屏幕高时（树莓派屏常见 1024×768）套一层滚动。"""
        outer = ttk.Frame(self.nb)
        self.nb.add(outer, text=title)
        cv = tk.Canvas(outer, highlightthickness=0, borderwidth=0, width=330)
        sb = ttk.Scrollbar(outer, orient='vertical', command=cv.yview)
        cv.configure(yscrollcommand=sb.set)
        sb.pack(side=tk.RIGHT, fill=tk.Y)
        cv.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        inner = ttk.Frame(cv, padding=6)
        win = cv.create_window((0, 0), window=inner, anchor='nw')
        inner._scroll_canvas = cv          # 滚轮绑定按页签各用各的 canvas
        self._map_scroll = cv

        def _resize(_=None):
            cv.configure(scrollregion=cv.bbox('all'))
            cv.itemconfigure(win, width=max(cv.winfo_width(), 300))

        inner.bind('<Configure>', _resize)
        cv.bind('<Configure>', _resize)
        return inner

    def _bind_wheel(self, widget, cv=None):
        """Linux 下滚轮是 Button-4/5（不是 MouseWheel），递归绑到页签里所有控件。

        cv 必须是本页签自己的滚动 canvas：两个页签都用滚动容器时，不能共用
        self._map_scroll，否则在一个页签上滚滚轮会去滚另一个页签。
        """
        if cv is None:
            cv = getattr(widget, '_scroll_canvas', self._map_scroll)

        def _wheel(ev):
            cv.yview_scroll(-3 if ev.num == 4 else 3, 'units')

        widget.bind('<Button-4>', _wheel)
        widget.bind('<Button-5>', _wheel)
        for ch in widget.winfo_children():
            self._bind_wheel(ch, cv)

    def _build_map_tab_controls(self):
        tab = self._scrollable_tab('雷达 / 地图')

        # ---- 雷达 / 串口 ----
        box = ttk.LabelFrame(tab, text='雷达 / 串口', padding=4)
        box.pack(fill=tk.X, pady=(0, 3))
        ports = self._ports()
        real = [p for p in ports if not p.startswith('(')]

        row = ttk.Frame(box); row.pack(fill=tk.X)
        ttk.Label(row, text='串口', width=6).pack(side=tk.LEFT)
        self.cb_port = ttk.Combobox(row, width=18, values=ports)
        self.cb_port.set(self._prefer_radar(real) if real else
                         self.cfg['lidar'].get('port', '/dev/ttyUSB0'))
        self.cb_port.pack(side=tk.LEFT, fill=tk.X, expand=True)
        ttk.Button(row, text='刷新', width=5,
                   command=lambda: self.cb_port.configure(values=self._ports())).pack(side=tk.LEFT)

        row = ttk.Frame(box); row.pack(fill=tk.X)
        ttk.Label(row, text='波特率', width=6).pack(side=tk.LEFT)
        self.cb_baud = ttk.Combobox(row, width=12,
                                    values=[115200, 153600, 230400, 460800])
        self.cb_baud.set(self.cfg['lidar'].get('baud', 230400))
        self.cb_baud.pack(side=tk.LEFT, fill=tk.X, expand=True)

        self.var_cw = tk.BooleanVar(value=self.field.angle_cw)
        ttk.Checkbutton(box, text='角度顺时针（D6 默认；南北镜像就点它）',
                        variable=self.var_cw,
                        command=self._apply_cw).pack(anchor='w')
        self.var_sim = tk.BooleanVar(value=not bool(real))
        ttk.Checkbutton(box, text='用模拟雷达（没插雷达也能演示）',
                        variable=self.var_sim).pack(anchor='w')

        row = ttk.Frame(box); row.pack(fill=tk.X, pady=4)
        self.btn_conn = ttk.Button(row, text='连接并开始', command=self.toggle_lidar)
        self.btn_conn.pack(side=tk.LEFT, fill=tk.X, expand=True)
        ttk.Button(row, text='停止', command=self.stop_lidar).pack(side=tk.LEFT, padx=(4, 0))

        # ---- 雷达安装位 ----
        box = ttk.LabelFrame(tab, text='雷达安装位置（场地系 mm/°，安装参数）', padding=4)
        box.pack(fill=tk.X, pady=3)
        row = ttk.Frame(box); row.pack(fill=tk.X)
        ttk.Label(row, text='放在', width=6).pack(side=tk.LEFT)
        self.cb_mount = ttk.Combobox(
            row, width=16, state='readonly',
            values=[z['name'] for z in self.field.start_zones] + ['自定义'])
        self.cb_mount.set(self.cfg['lidar'].get('mount', '启停区1'))
        self.cb_mount.pack(side=tk.LEFT, fill=tk.X, expand=True)
        self.cb_mount.bind('<<ComboboxSelected>>', lambda e: self._apply_mount())

        gxy = ttk.Frame(box); gxy.pack(fill=tk.X)
        self.ent_lx = self._grid_entry(gxy, 0, 0, 'x', self.field.lidar_x, self._apply_lidar_mount)
        self.ent_ly = self._grid_entry(gxy, 0, 1, 'y', self.field.lidar_y, self._apply_lidar_mount)
        self.ent_lz = self._row_entry(box, 'yaw (°)', self.field.lidar_yaw,
                                      self._apply_lidar_mount)
        rw = ttk.Frame(box); rw.pack(fill=tk.X)
        ttk.Label(rw, text='微调', width=6).pack(side=tk.LEFT)
        for txt, d in (('◀ 15°', -15), ('◀ 5°', -5), ('5° ▶', 5), ('15° ▶', 15)):
            ttk.Button(rw, text=txt, width=5,
                       command=lambda dd=d: self._nudge_yaw(dd)).pack(side=tk.LEFT, padx=1)
        ttk.Button(box, text='雷达 = 车起点（雷达装在车上时用）',
                   command=self._mount_from_start).pack(fill=tk.X, pady=(2, 0))

        # ---- 雷达相对车体（旋转扫描用这一组） ----
        mbox = ttk.LabelFrame(tab, text='雷达相对车体（车体系 mm/°，旋转扫描用）', padding=4)
        mbox.pack(fill=tk.X, pady=3)
        self.var_oncar = tk.BooleanVar(value=self.lidar_on_car)
        ttk.Checkbutton(mbox, text='雷达装在车上（随车转，用下面这组偏置）',
                        variable=self.var_oncar,
                        command=self._apply_mount_rel).pack(anchor='w')
        mf = ttk.Frame(mbox); mf.pack(fill=tk.X)
        self.ent_mdx = self._grid_entry(mf, 0, 0, 'dx', self.lidar_dx, self._apply_mount_rel)
        self.ent_mdy = self._grid_entry(mf, 0, 1, 'dy', self.lidar_dy, self._apply_mount_rel)
        mf2 = ttk.Frame(mbox); mf2.pack(fill=tk.X)
        self.ent_mdyaw = self._row_entry(mf2, 'yaw_rel(°)', self.lidar_dyaw,
                                         self._apply_mount_rel)
        ttk.Label(mbox, foreground='#6b6b6b', justify='left', wraplength=330, text=(
            'dx 向车头、dy 向车左（mm）。雷达 0° 朝车头 → yaw_rel=0、dx≈+150（车长一半）；'
            '装车尾就是 yaw_rel=180、dx≈-150。雷达装车上时，上面那组场地 x/y/yaw 不参与换算。')
        ).pack(anchor='w', pady=(2, 0))

        # ---- 车起点 / 里程计原点 ----
        box = ttk.LabelFrame(tab, text='车起点（场地系 mm/°，安装参数）', padding=4)
        box.pack(fill=tk.X, pady=3)
        srow = ttk.Frame(box); srow.pack(fill=tk.X, pady=(0, 2))
        ttk.Label(srow, text='发车启停区', width=10).pack(side=tk.LEFT)
        self.cb_start_zone = ttk.Combobox(
            srow, width=12, state='readonly',
            values=[z['name'] for z in self.field.start_zones])
        self.cb_start_zone.set(self.start_zone)
        self.cb_start_zone.pack(side=tk.LEFT, fill=tk.X, expand=True)
        self.cb_start_zone.bind('<<ComboboxSelected>>',
                                lambda e: self._calibrate_odom_start())
        gf = ttk.Frame(box); gf.pack(fill=tk.X)
        self.ent_rx = self._grid_entry(gf, 0, 0, 'x', self.robot_start[0],
                                       self._apply_robot_start)
        self.ent_ry = self._grid_entry(gf, 0, 1, 'y', self.robot_start[1],
                                       self._apply_robot_start)
        gf2 = ttk.Frame(box); gf2.pack(fill=tk.X)
        ttk.Label(gf2, text='yaw (°)').pack(side=tk.LEFT)
        self.ent_rdeg = ttk.Entry(gf2, width=8)
        self.ent_rdeg.insert(0, f'{self.robot_start[2]:g}')
        self.ent_rdeg.pack(side=tk.LEFT, padx=(2, 6))
        self.ent_rdeg.bind('<Return>', lambda e: self._apply_robot_start())
        ttk.Button(gf2, text='应用', command=self._apply_robot_start).pack(side=tk.LEFT)
        ttk.Label(box, foreground='#a05a00', wraplength=330,
                  text='发车前选启停区并点下面按钮：任务开头的 init 会把 odom 写成固定场地坐标'
                       '（0.15,0.15,0 或 0.15,2.25,0）。x/y/yaw 只是换算参数，不会改 odom。'
                  ).pack(anchor='w', pady=(2, 0))
        self.cal_var = tk.StringVar(value='发车准备: 未设置')
        ttk.Label(box, textvariable=self.cal_var, foreground='#7a4fbf').pack(
            anchor='w', pady=(2, 0))
        ttk.Button(box, text='发车准备：应用所选启停区（写 odom 锚点）',
                   command=self._calibrate_odom_start).pack(fill=tk.X, pady=(2, 0))

        # ---- 操作 ----
        box = ttk.LabelFrame(tab, text='扫描 / 规划', padding=4)
        box.pack(fill=tk.X, pady=3)
        ttk.Button(box, text='① 扫描建图（扫几圈后冻结）',
                   command=self.start_scan).pack(fill=tk.X, pady=1)
        ttk.Button(box, text='② 重新识别障碍', command=self.detect).pack(fill=tk.X, pady=1)
        ttk.Button(box, text='③ 规划到目标（也可直接点地图）',
                   command=self.plan_to_goal).pack(fill=tk.X, pady=1)
        ttk.Button(box, text='清空点云', command=self.clear_scan).pack(fill=tk.X, pady=1)
        ttk.Button(box, text='保存场地参数', command=self.save_cfg).pack(fill=tk.X, pady=1)

        # ---- 旋转扫描：车原地转，雷达边转边扫 ----
        span = ttk.LabelFrame(tab, text='旋转扫描（车原地转，雷达边转边扫）', padding=4)
        span.pack(fill=tk.X, pady=3)
        ttk.Label(span, justify='left', text=(
            '车体两侧被挡住，静止时只能看到车头一个扇区。转车把这个扇区\n'
            '搬到别的朝向，拼起来才覆盖全场。需先标定车起点、车要能原地转。')
        ).pack(anchor='w')

        srow = ttk.Frame(span)
        srow.pack(fill=tk.X, pady=(3, 0))
        ttk.Label(srow, text='角速度°/s').pack(side=tk.LEFT)
        self.ent_spin_speed = ttk.Entry(srow, width=5)
        self.ent_spin_speed.insert(0, f'{self.spin_speed:g}')
        self.ent_spin_speed.pack(side=tk.LEFT, padx=(2, 6))
        ttk.Label(srow, text='总转角°').pack(side=tk.LEFT)
        self.ent_spin_target = ttk.Entry(srow, width=5)
        self.ent_spin_target.insert(0, f'{self.spin_target:g}')
        self.ent_spin_target.pack(side=tk.LEFT, padx=(2, 6))

        srow2 = ttk.Frame(span)
        srow2.pack(fill=tk.X, pady=(2, 0))
        ttk.Label(srow2, text='视野°').pack(side=tk.LEFT)
        self.ent_spin_fov = ttk.Entry(srow2, width=5)
        self.ent_spin_fov.insert(0, f'{self.lidar_fov:g}')
        self.ent_spin_fov.pack(side=tk.LEFT, padx=(2, 6))
        ttk.Label(srow2, text='方向').pack(side=tk.LEFT)
        self.cb_spin_dir = ttk.Combobox(srow2, width=12, state='readonly',
                                        values=('自动（朝场心）', '逆时针', '顺时针'))
        if abs(self.spin_sign) < 0.5:
            self.cb_spin_dir.set('自动（朝场心）')
        else:
            self.cb_spin_dir.set('顺时针' if self.spin_sign < 0 else '逆时针')
        self.cb_spin_dir.pack(side=tk.LEFT, padx=(2, 0))

        srow3 = ttk.Frame(span)
        srow3.pack(fill=tk.X, pady=(2, 0))
        ttk.Label(srow3, text='目标雷达朝向°').pack(side=tk.LEFT)
        self.ent_spin_abs = ttk.Entry(srow3, width=6)
        self.ent_spin_abs.pack(side=tk.LEFT, padx=(2, 4))
        ttk.Label(srow3, foreground='#6b6b6b',
                  text='留空=按转角转；填了就转到这个绝对朝向（如 270=正下）'
                  ).pack(side=tk.LEFT)

        ttk.Button(span, text='④ 旋转扫描（边转边扫，转完自动停）',
                   command=self.start_spin_scan).pack(fill=tk.X, pady=(3, 1))
        ttk.Button(span, text='停止旋转（立刻发 0 速度）',
                   command=lambda: self.stop_spin_scan('手动停止')
                   ).pack(fill=tk.X, pady=1)
        self.var_spin_close = tk.BooleanVar(value=self.spin_close_after)
        ttk.Checkbutton(span, text='动作扫描结束后断开雷达（D6 停转、释放串口）',
                        variable=self.var_spin_close,
                        command=self._apply_spin_close).pack(anchor='w')
        ttk.Label(span, foreground='#6b6b6b', justify='left', text=(
            '勾上后，导航/九点任务里每个 ≥60° 的原地转都会拆成'
            '「走到点 → spin_scan 转过去」。每用一次会清空点云重扫，'
            '所以只建议开局那一下勾着，跑图中途别开。')
        ).pack(anchor='w')
        ttk.Label(span, foreground='#6b6b6b', justify='left', text=(
            '角速度 ≤45°/s：一圈 100ms，转太快同一帧内车已经转过好几度，\n'
            '远处点云会拖成扇形。车头角来自 F407 里程计（50Hz），不需要改固件。')
        ).pack(anchor='w', pady=(2, 0))

        # 模拟雷达时手上有抽签位置，就照着实摆；再点一次同一个障碍 = 删掉
        self.var_edit_obs = tk.BooleanVar(value=False)
        ttk.Checkbutton(box, text='手动布置障碍（点地图 加/删 圆柱）',
                        variable=self.var_edit_obs,
                        command=self._redraw).pack(anchor='w', pady=(2, 0))

        # 工位停车点：勾上以后点地图，把下拉框里那个工位的 approach 挪过去
        zrow = ttk.Frame(box); zrow.pack(fill=tk.X, pady=(3, 0))
        self.var_edit_zone = tk.BooleanVar(value=False)
        ttk.Checkbutton(zrow, text='点地图设置工位',
                        variable=self.var_edit_zone).pack(side=tk.LEFT)
        self.cb_zone = ttk.Combobox(
            zrow, width=7, state='readonly',
            values=[z.get('name', '') for z in self.cfg.get('work_zones', [])])
        if self.cb_zone['values']:
            self.cb_zone.current(0)
        self.cb_zone.pack(side=tk.LEFT, padx=(6, 0))

        row = ttk.Frame(box); row.pack(fill=tk.X, pady=(2, 0))
        ttk.Label(row, text='目标格').pack(side=tk.LEFT)
        self.ent_cell = ttk.Entry(row, width=6)
        self.ent_cell.insert(0, 'C3')
        self.ent_cell.pack(side=tk.LEFT, padx=2)
        self.ent_cell.bind('<Return>', lambda e: self.goto_cell())
        ttk.Button(row, text='规划', width=4, command=self.goto_cell).pack(side=tk.LEFT)

        row2 = ttk.Frame(box); row2.pack(fill=tk.X, pady=(2, 0))
        ttk.Label(row2, text='目标场地(m)').pack(side=tk.LEFT)
        self.ent_gx = ttk.Entry(row2, width=7)
        self.ent_gx.pack(side=tk.LEFT, padx=(2, 0))
        ttk.Label(row2, text=',').pack(side=tk.LEFT)
        self.ent_gy = ttk.Entry(row2, width=7)
        self.ent_gy.pack(side=tk.LEFT, padx=2)
        ttk.Label(row2, text='m').pack(side=tk.LEFT)
        for e in (self.ent_gx, self.ent_gy):
            e.bind('<Return>', lambda ev: self.goto_odom())
        ttk.Button(row2, text='规划', width=4, command=self.goto_odom).pack(side=tk.LEFT)

        # ---- 选项 ----
        box = ttk.LabelFrame(tab, text='选项', padding=4)
        box.pack(fill=tk.X, pady=3)
        cf0 = ttk.Frame(box); cf0.pack(fill=tk.X)
        self.var_strict = tk.BooleanVar(value=True)
        self.var_line = tk.BooleanVar(value=True)
        ttk.Checkbutton(cf0, text='整格封锁', variable=self.var_strict,
                        command=self._replan_soft).grid(row=0, column=0, sticky='w')
        ttk.Checkbutton(cf0, text='沿格中线', variable=self.var_line,
                        command=self._replan_soft).grid(row=0, column=1, sticky='w', padx=(8, 0))
        cf1 = ttk.Frame(box); cf1.pack(fill=tk.X)
        self.var_grid = tk.BooleanVar(value=True)
        self.var_snap = tk.BooleanVar(value=True)
        ttk.Checkbutton(cf1, text='显示网格', variable=self.var_grid,
                        command=self._redraw).grid(row=0, column=0, sticky='w')
        ttk.Checkbutton(cf1, text='吸附格心', variable=self.var_snap,
                        command=self._redraw).grid(row=0, column=1, sticky='w', padx=(8, 0))
        # field.json 里 drivable.white=false 是"只走灰色田字形车道"。
        # 注意：ring_mm=550 时外圈+十字已经把全场铺满，这个开关没有区别；
        # 只有 ring_mm 调小、黄块和墙之间留出白区时，打开它才能压白区绕障。
        self.var_white = tk.BooleanVar(value=self.field.white_drivable)
        ttk.Checkbutton(box, text='白区可走（关 = 只走灰色车道）',
                        variable=self.var_white,
                        command=self._apply_white).pack(anchor='w')

        # ---- 任务路线 ----
        box = ttk.LabelFrame(tab, text='九点任务路线（节点页的路线名）', padding=4)
        box.pack(fill=tk.X, pady=3)
        row = ttk.Frame(box); row.pack(fill=tk.X)
        ttk.Button(row, text='规划全程（只算路，不动车）', command=self.plan_mission).pack(
            side=tk.LEFT, fill=tk.X, expand=True)
        ttk.Button(row, text='清空', width=5, command=self.clear_route).pack(side=tk.LEFT)
        ttk.Button(box, text='直接输入九节点坐标（场地系 m）',
                   command=self._open_node_coords).pack(fill=tk.X, pady=(2, 0))
        self.mission_info = tk.StringVar(value='还没规划')
        ttk.Label(box, textvariable=self.mission_info, foreground=C_PATH,
                  wraplength=330).pack(anchor='w', pady=(2, 0))

        # ---- 检出障碍 ----
        box = ttk.LabelFrame(tab, text='检出的障碍', padding=4)
        box.pack(fill=tk.BOTH, expand=True, pady=(3, 0))
        self.lst = tk.Listbox(box, height=3, font=('Consolas', 9))
        self.lst.pack(fill=tk.BOTH, expand=True)

        self._fill_mission_list()
        self._bind_wheel(tab)
        map_cv = self._map_scroll
        wrap = lambda ev: map_cv.yview_scroll(-3 if ev.num == 4 else 3, 'units')
        map_cv.bind('<Button-4>', wrap)
        map_cv.bind('<Button-5>', wrap)

    # ---------- 小工具（布局） ----------

    def _row_entry(self, parent, label, value, cb):
        row = ttk.Frame(parent); row.pack(fill=tk.X, pady=0)
        ttk.Label(row, text=label, width=9).pack(side=tk.LEFT)
        e = ttk.Entry(row, width=9)
        e.insert(0, f'{float(value):g}')
        e.pack(side=tk.LEFT, fill=tk.X, expand=True)
        e.bind('<Return>', lambda ev: cb())
        e.bind('<FocusOut>', lambda ev: cb())
        return e

    def _grid_entry(self, parent, r, c, label, value, cb):
        ttk.Label(parent, text=label).grid(row=r, column=c * 2, sticky='w')
        e = ttk.Entry(parent, width=6)
        e.insert(0, f'{float(value):g}')
        e.grid(row=r, column=c * 2 + 1, sticky='we', padx=(2, 8), pady=1)
        e.bind('<Return>', lambda ev: cb())
        e.bind('<FocusOut>', lambda ev: cb())
        parent.columnconfigure(c * 2 + 1, weight=1)
        return e

    @staticmethod
    def _ports():
        try:
            from serial.tools import list_ports
        except Exception:
            return ['(未装 pyserial)']
        out = []
        for p in list_ports.comports():
            desc = (p.description or '').strip()
            out.append(f'{p.device} · {desc}' if desc else p.device)
        return out or ['(没插串口)']

    def _port_name(self):
        return self.cb_port.get().strip().split('·')[0].split(' ')[0].strip()

    @staticmethod
    def _prefer_radar(ports):
        keys = ('CH340', 'CP210', 'FTDI', 'SILICON', 'USB-SERIAL', 'USB 串行')
        for p in ports:
            if any(k.upper() in p.upper() for k in keys):
                return p
        return ports[0] if ports else '/dev/ttyUSB0'

    @staticmethod
    def _set(entry, value):
        entry.delete(0, tk.END)
        entry.insert(0, f'{float(value):g}')

    @staticmethod
    def _num(entry, default):
        try:
            return float(entry.get())
        except Exception:
            return float(default)

    def _set_status(self, s):
        self.status.set(s)

    # ==================== 参数改动 ====================

    def _apply_mount(self):
        name = self.cb_mount.get()
        for z in self.field.start_zones:
            if z['name'] == name:
                # 新坐标系：车在启停区时车头朝 +x（0°）。雷达装在车上，
                # 场地 x/y/yaw 只是模拟/静态显示用，真正参与旋转扫描的是 mount_rel。
                self._set(self.ent_lx, z['cx'])
                self._set(self.ent_ly, z['cy'])
                self._set(self.ent_lz, 0.0)
                self._apply_lidar_mount()
                return

    def _mount_from_start(self):
        x, y, deg = self.robot_start
        lx, ly, lyaw = spin_scan.lidar_pose(
            x, y, deg, self.lidar_dx, self.lidar_dy, self.lidar_dyaw)
        self._set(self.ent_lx, lx)
        self._set(self.ent_ly, ly)
        self._set(self.ent_lz, lyaw)
        self.cb_mount.set('自定义')
        self._apply_lidar_mount()
        self._set_status('雷达位姿 = 车起点 + mount_rel。雷达装在车上时用这个。')

    def _apply_lidar_mount(self):
        self.field.lidar_x = self._num(self.ent_lx, self.field.lidar_x)
        self.field.lidar_y = self._num(self.ent_ly, self.field.lidar_y)
        self.field.lidar_yaw = self._num(self.ent_lz, self.field.lidar_yaw)
        self.cfg['lidar']['x'] = self.field.lidar_x
        self.cfg['lidar']['y'] = self.field.lidar_y
        self.cfg['lidar']['yaw_deg'] = self.field.lidar_yaw
        self.cfg['lidar']['mount'] = self.cb_mount.get()
        self.cfg['lidar']['angle_cw'] = self.field.angle_cw
        if self.raw_points:
            self._reproject()
            self.detect()
        else:
            self._redraw()

    def _apply_mount_rel(self):
        """雷达相对车体的安装偏置：旋转扫描（车边转边扫）全靠这一组。

        雷达 0° 朝车头 → yaw_rel=0；装车尾朝后 → yaw_rel=180。
        填错的表现是整张点云绕车拧一个固定角度，而且旋转扫描时拧的角度会跟着
        车头一起变，看起来像"越转越歪"。
        """
        self.lidar_on_car = bool(self.var_oncar.get())
        self.lidar_dx = self._num(self.ent_mdx, self.lidar_dx)
        self.lidar_dy = self._num(self.ent_mdy, self.lidar_dy)
        self.lidar_dyaw = self._num(self.ent_mdyaw, self.lidar_dyaw)
        self.cfg.setdefault('lidar', {})['on_car'] = self.lidar_on_car
        self.cfg['lidar']['mount_rel'] = {'dx_mm': self.lidar_dx,
                                          'dy_mm': self.lidar_dy,
                                          'yaw_deg': self.lidar_dyaw}
        if self.raw_points and not self.spinning:
            self._reproject()
        self._need_redraw = True
        self._set_status(
            f'雷达相对车体：{"装在车上" if self.lidar_on_car else "固定在场边"} '
            f'dx={self.lidar_dx:g} dy={self.lidar_dy:g} yaw_rel={self.lidar_dyaw:g}°'
            f'| 雷达轴在场地的方向 = 车头 + {self.lidar_dyaw:g}°')

    def _apply_robot_start(self):
        self.robot_start = (self._num(self.ent_rx, self.robot_start[0]),
                            self._num(self.ent_ry, self.robot_start[1]),
                            self._num(self.ent_rdeg, self.robot_start[2]))
        self.cfg['robot_start'] = {'x': self.robot_start[0],
                                   'y': self.robot_start[1],
                                   'yaw_deg': self.robot_start[2]}
        # odom=固定场地坐标：手动改起点时锚点跟着走。
        self.odom_start = [self.robot_start[0] / 1000.0,
                           self.robot_start[1] / 1000.0,
                           self.robot_start[2]]
        self._set_status(
            f'车起点更新为 ({self.robot_start[0]:.0f}, {self.robot_start[1]:.0f}) '
            f'yaw={self.robot_start[2]:.0f}°；odom 锚点同步。'
            f'注意：必须和发车时车的真实位姿一致。')
        self._redraw()

    def _apply_cw(self):
        self.field.angle_cw = bool(self.var_cw.get())
        self.field.angle_sign = -1.0 if self.field.angle_cw else 1.0
        self.cfg['lidar']['angle_cw'] = self.field.angle_cw
        if self.raw_points:
            self._reproject()
            self.detect()
        else:
            self._redraw()
        self._set_status('角度方向：' + ('顺时针为正（已取反）' if self.field.angle_cw
                                        else '逆时针为正（不取反）'))

    def _nudge_yaw(self, delta):
        """雷达朝向微调。雷达装在车头上，所以**车起点朝向一起改**——
        否则只转雷达箭头、车还斜着停在原地，地图和车对不上。
        如果确实是"雷达和车头有安装偏角"，改完再把车起点 yaw 单独调回去。
        """
        cur = self._num(self.ent_lz, self.field.lidar_yaw)
        self._set(self.ent_lz, (cur + delta) % 360)
        self._apply_lidar_mount()
        self._set_status(f'yaw = {(cur + delta) % 360:.0f}°（点云和实景对上了就停）')

    def _reproject(self):
        """改 yaw / 角度方向后，用原始回波立刻重算世界坐标，不用重扫。

        雷达装在车上时按"车当前位姿 + 相对偏置"重算（车没动才成立）；
        固定在场边时仍用场地安装位姿。旋转扫描攒下的点没有逐点位姿，
        这函数重算不准 —— 调用方（_apply_mount_rel）已经挡掉运行中的情况。
        """
        if self.lidar_on_car:
            lp = self._lidar_pose_field()
            self.points = [(*spin_scan.point_from_scan(lp, a, d, self.field.angle_sign), i)
                           for (a, d, i) in self.raw_points]
        else:
            self.points = [(*self.field.lidar_to_world(a, d), i)
                           for (a, d, i) in self.raw_points]

    def _apply_white(self):
        """切换"白区能不能走"，重建可通行掩码并重新规划。"""
        self.field.white_drivable = bool(self.var_white.get())
        self.cfg['drivable']['white'] = self.field.white_drivable
        self.mask = self.grid.build_drivable()
        self._set_status('白区可走：' + ('是（除淡黄块外都能走）' if self.field.white_drivable
                                        else '否（只走灰色车道 + 启停区）'))
        self._replan_soft()

    def save_cfg(self):
        try:
            with open(self.cfg_path, 'w', encoding='utf-8') as f:
                json.dump(self.cfg, f, ensure_ascii=False, indent=2)
            self._set_status(f'已保存到 {self.cfg_path}')
        except Exception as e:
            messagebox.showerror('保存失败', str(e))

    # ==================== 坐标换算 ====================

    def _odom_to_field(self, x, y, th):
        """里程计(米/弧度) → 场地(mm/度)。

        对应关系：里程计 odom_start ↔ 场地 robot_start。
        dq = 车起点场地朝向 − 车起点里程计朝向，就是两个坐标系的旋转差。
        """
        rx, ry, rdeg = self.robot_start
        ox0, oy0, odeg0 = self.odom_start
        dq_deg = rdeg - (odeg0 if odeg0 is not None else 0.0)
        dq = math.radians(dq_deg)
        c, s = math.cos(dq), math.sin(dq)
        dx, dy = (x - ox0) * 1000.0, (y - oy0) * 1000.0
        return (rx + dx * c - dy * s,
                ry + dx * s + dy * c,
                wrap_deg(math.degrees(th) + dq_deg))

    def _field_to_odom(self, fx, fy, fdeg):
        """场地(mm/度) → 里程计(米/弧度)。"""
        rx, ry, rdeg = self.robot_start
        ox0, oy0, odeg0 = self.odom_start
        dq_deg = rdeg - (odeg0 if odeg0 is not None else 0.0)
        dq = math.radians(dq_deg)
        c, s = math.cos(dq), math.sin(dq)
        dx, dy = fx - rx, fy - ry
        ox = ox0 + (dx * c + dy * s) / 1000.0
        oy = oy0 + (-dx * s + dy * c) / 1000.0
        return ox, oy, math.radians(wrap_deg(fdeg - dq_deg))

    def _selected_start_zone(self):
        """当前选中的启停区（GUI 下拉框优先，其次 field.json 的 mission.start_zone）。"""
        name = ''
        try:
            name = self.cb_start_zone.get()
        except Exception:
            name = getattr(self, 'start_zone', '')
        for z in self.field.start_zones:
            if z['name'] == name:
                return z
        return self.field.start_zones[0] if self.field.start_zones else None

    def _calibrate_odom_start(self):
        """发车准备：把所选启停区设成 START，并把场地锚点写成固定场地坐标。

        注意：这是 ROS 侧 odom 的软重置（任务开头的 init 会发 /set_odom），
        不是把 IMU 原始 yaw 清零。车此刻必须真的在所选启停区中心、车头朝 +x。
        """
        z = self._selected_start_zone()
        if z is None:
            messagebox.showwarning('没有启停区', 'field.json 里没有启停区配置。')
            return
        self.robot_start = (float(z['cx']), float(z['cy']), 0.0)
        self.odom_start = [z['cx'] / 1000.0, z['cy'] / 1000.0, 0.0]
        self.cfg['robot_start'] = {'x': self.robot_start[0],
                                   'y': self.robot_start[1],
                                   'yaw_deg': 0.0}
        self.cfg.setdefault('mission', {})['start_zone'] = z['name']
        self.field.mission_start_zone = z['name']
        self.start_zone = z['name']
        for ent, val in ((self.ent_rx, self.robot_start[0]),
                         (self.ent_ry, self.robot_start[1]),
                         (self.ent_rdeg, 0.0)):
            try:
                ent.delete(0, tk.END)
                ent.insert(0, f'{val:g}')
            except Exception:
                pass
        self.cal_var.set(
            f'发车准备: {z["name"]} 中心 ({z["cx"]:.0f},{z["cy"]:.0f})mm '
            f'= odom ({z["cx"]/1000:.3f},{z["cy"]/1000:.3f})m θ=0°')
        # 真正把 /set_odom 发给 planner；成功时 /odom 会变成固定场地坐标。
        init_cmd = [{'cmd': 'init',
                     'x_m': round(z['cx'] / 1000.0, 3),
                     'y_m': round(z['cy'] / 1000.0, 3),
                     'yaw_deg': 0.0}]
        try:
            sent = bool(self._send_commands(init_cmd))
        except Exception:  # noqa: BLE001
            sent = False
        if sent:
            self._set_status(
                f'已发送 init：把 odom 写成 ({z["cx"]/1000:.3f},'
                f'{z["cy"]/1000:.3f},0)；等 /odom 更新后地图上的车会到{z["name"]}。')
        else:
            self._set_status(
                f'没连上 motion_planner：只更新了界面锚点（{z["name"]}）。'
                f'先启动 run_car.sh，再点【发车准备】。')
        # 启停区变了，旧的 mission_legs 还是按旧 START 算的，必须重规划。
        self.mission_legs = []
        try:
            self.mission_info.set('还没规划（启停区已切换，请重新点【规划全程】）')
        except Exception:  # noqa: BLE001
            pass
        self._redraw()

    def _send_commands(self, cmds):
        """发序列；带 init 时把 GUI 锚点直接设成 init 目标。

        固定场地系下 /odom 就是场地坐标：init/calibrate 的 /set_odom 会直接改变
        /odom，GUI 不需要（也不能）再挪 odom_start，否则车会飞出地图。
        """
        for c in cmds:
            if isinstance(c, dict) and c.get('cmd') == 'init':
                try:
                    x = float(c.get('x_m', 0.0))
                    y = float(c.get('y_m', 0.0))
                    yaw = float(c.get('yaw_deg', 0.0) or 0.0)
                except (TypeError, ValueError):
                    break
                self.odom_start = [x, y, yaw]
                self.robot_start = (x * 1000.0, y * 1000.0, yaw)
                self.cfg['robot_start'] = {'x': self.robot_start[0],
                                           'y': self.robot_start[1],
                                           'yaw_deg': yaw}
                self._last_car_pose = self.robot_start
                break
        self._ignore_next_odom_shift = False
        return self.node.send_sequence(cmds)

    def _apply_odom_shift(self, tx: float, ty: float, tth: float):
        """固定场地系：/odom 本身就是场地坐标，/set_odom 已经直接改了 /odom，
        GUI 锚点保持 init 目标不动。再挪锚点会把车推到地图外。"""
        self._set_status(
            f'收到 /set_odom 矫正（{tx:+.3f},{ty:+.3f}m '
            f'{math.degrees(tth):+.1f}°）：/odom 已是场地坐标，锚点保持')
        self._need_redraw = True

    def _robot_field(self):
        """车当前在场地里的位姿。没有里程计或没标定就按"车在起点"算。"""
        o = self.node.odom
        if o is None or self.odom_start[2] is None:
            return self.robot_start
        return self._odom_to_field(*o)

    # ---------- 界面口径：一律里程计（米/度） ----------

    def _odom_of_field(self, fx, fy):
        """场地坐标 → 里程计 (米)。没标定车起点时返回 None。"""
        if self.odom_start[2] is None:
            return None
        ox, oy, _ = self._field_to_odom(fx, fy, 0.0)
        return ox, oy

    def _odom_str(self, fx, fy):
        """界面统一显示固定场地坐标（米），不再显示里程计。"""
        return f'场地 ({fx / 1000.0:+.3f}, {fy / 1000.0:+.3f}) m'

    def _odom_xy_str(self, fx, fy):
        """紧凑版，给列表用。"""
        return f'({fx / 1000.0:+.2f},{fy / 1000.0:+.2f})m'

    # ==================== 雷达开关 ====================

    def toggle_lidar(self):
        if self.lidar is not None:
            self.stop_lidar()
            return
        self._apply_lidar_mount()
        source = str((self.cfg.get('lidar', {}) or {}).get('source', 'serial'))
        if self.var_sim.get():
            self.lidar = lidar_d6.SimLidar(
                self.field, self._sim_obstacles(), on_frame=self._on_frame,
                on_log=lambda s: self.lidar_q.put(('log', s)))
        elif source == 'ros':
            topic = str((self.cfg.get('lidar', {}) or {}).get('topic', '/d6/scan_raw'))
            self.lidar = RosLidar(
                self.node, topic, self._on_frame,
                on_log=lambda s: self.lidar_q.put(('log', s)))
        else:
            self.lidar = lidar_d6.D6Lidar(
                self._port_name(), int(self.cb_baud.get()), on_frame=self._on_frame,
                on_log=lambda s: self.lidar_q.put(('log', s)))
        if not self.lidar.open():
            err = getattr(self.lidar, 'error', '打开失败')
            self.lidar = None
            messagebox.showerror('雷达打不开', err)
            return
        self.btn_conn.configure(text='断开')
        if self.var_sim.get():
            mode = '模拟'
        elif source == 'ros':
            mode = f'ROS {topic}'
        else:
            mode = f'真机 {self._port_name()}'
        self._set_status(f'【{mode}】已连接，点【① 扫描建图】开始（扫描时车保持静止）')

    def stop_lidar(self):
        if self.lidar:
            self.lidar.close()
            self.lidar = None
        self.scanning = False
        self.btn_conn.configure(text='连接并开始')
        self._need_redraw = True

    def _sim_obstacles(self):
        obs = [{'x': c['x'], 'y': c['y'], 'r': mapping._ob_radius(c), 'intensity': 60}
               for c in self.obstacles]
        if not obs:
            # 不再自动塞演示圆柱：障碍摆哪儿由【手动布置障碍】决定。
            # 只保留原料区转盘——它是真实凸起的实体，雷达本来就会扫到它。
            obs = [{'x': 1200, 'y': 50, 'r': 150, 'intensity': 90}]
        return obs

    # ==================== 雷达数据（后台线程 → 队列） ====================

    def _on_frame(self, pts, ring):
        # 只在扫描阶段收数据；扫完冻结，避免比赛途中地图一直变。
        if self.scanning:
            # 旋转扫描：车头角必须在"这一帧到达时"取一次，不能等到 GUI 排空队列
            # 再取 —— 那时车已经转过去了，整帧点云会被拧一个角度。
            pose = None
            if self.spinning:
                try:
                    pose = self._robot_field()
                except Exception:
                    pose = None
            self.lidar_q.put(('frame', (pts, ring, pose)))

    def _lidar_pose_field(self, robot_pose=None):
        """雷达在场地系的位姿 (x, y, yaw_deg)。

        · 雷达装在车上（默认）：跟着车体位姿 + 安装偏置走，车一转它就转
        · 雷达固定在场边：始终用 field.json 里的 lidar.x/y/yaw_deg
        """
        if not self.lidar_on_car:
            return (self.field.lidar_x, self.field.lidar_y, self.field.lidar_yaw)
        rx, ry, ryaw = robot_pose if robot_pose is not None else self._robot_field()
        return spin_scan.lidar_pose(float(rx), float(ry), float(ryaw),
                                    self.lidar_dx, self.lidar_dy, self.lidar_dyaw)

    def _drain(self):
        got = False
        while True:
            try:
                kind, payload = self.lidar_q.get_nowait()
            except queue.Empty:
                break
            if kind == 'log':
                self._set_status(str(payload))
            elif kind == 'frame':
                if len(payload) >= 3:
                    pts, ring, pose = payload[0], payload[1], payload[2]
                else:
                    pts, ring = payload[0], payload[1]
                    pose = None
                if ring and self.scanning:
                    self.scan_revs_done += 1
                # 旋转扫描的每帧位姿只算一次，别在点的循环里重复算
                lpose = self._lidar_pose_field(pose) if pose is not None else None
                for ang, d, inten in pts:
                    if (d < self.cfg['scan']['range_min_mm']
                            or d > self.cfg['scan']['range_max_mm']):
                        continue
                    self.raw_points.append((ang, d, inten))
                    if lpose is None:
                        x, y = self.field.lidar_to_world(ang, d)
                    else:
                        x, y = spin_scan.point_from_scan(
                            lpose, ang, d, self.field.angle_sign)
                    self.points.append((x, y, inten))
                got = True
                # 圈数到了就冻结；旋转扫描走自己的完成判据（按角度，不按圈数）
                if (self.scanning and not self.spinning
                        and self.scan_revs_done >= self.scan_target_revs):
                    self._finish_scan()
        return got

    # ==================== 扫描 / 识别 ====================

    def start_scan(self):
        if self.lidar is None:
            messagebox.showinfo('先连雷达', '先点【连接并开始】（没硬件就勾模拟雷达）')
            return
        self.raw_points = []
        self.points = []
        self.obstacles = []
        self.blocked_cells = set()
        self.plan = None
        self.lst.delete(0, tk.END)
        self.scanning = True
        self.scan_revs_done = 0
        self.scan_target_revs = int(self.cfg['scan']['revolutions'])
        self._set_status(f'正在扫描 … 目标 {self.scan_target_revs} 圈（车保持静止，雷达视野里别站人）')

    def _finish_scan(self):
        self.scanning = False
        self._set_status(f'扫描完成：{len(self.points)} 个回波点，开始识别')
        self.detect()

    # ==================== 旋转扫描（车原地转 + 边转边扫） ====================

    def _apply_spin_close(self):
        """勾/取消「动作扫描结束后断开雷达」。"""
        self.spin_close_after = bool(self.var_spin_close.get())
        self.cfg.setdefault('scan', {}).setdefault('spin', {})[
            'close_after_action'] = self.spin_close_after
        self._set_status(
            '动作扫描结束后：断开雷达（省电、释放串口）' if self.spin_close_after
            else '动作扫描结束后：雷达保持连接（只是不再攒点）')

    def _read_spin_params(self):
        """把界面上的三个数字读回来（非法输入就退回原值，不让界面崩）。"""
        def _num(entry, lo, hi, cur):
            try:
                v = float(entry.get())
            except (ValueError, tk.TclError):
                return cur
            return max(lo, min(hi, v))

        self.spin_speed = _num(self.ent_spin_speed, 5.0, 45.0, self.spin_speed)
        self.spin_target = _num(self.ent_spin_target, 10.0, 720.0, self.spin_target)
        self.lidar_fov = _num(self.ent_spin_fov, 20.0, 359.0, self.lidar_fov)
        txt = str(self.cb_spin_dir.get())
        if txt.startswith('自动'):
            self.spin_sign = spin_scan.SIGN_AUTO
        else:
            self.spin_sign = -1.0 if txt.startswith('顺') else 1.0

        # 目标绝对朝向：留空 = 按"总转角"转；填了就按最短弧转到那个方向
        try:
            t = str(self.ent_spin_abs.get()).strip()
            self.spin_abs = spin_scan.wrap_deg(float(t)) if t else None
        except (ValueError, tk.TclError):
            self.spin_abs = None
        # 回写一次，让被夹到范围内的值显示出来（比如填 200 会被压到 45）
        for ent, v in ((self.ent_spin_speed, self.spin_speed),
                       (self.ent_spin_target, self.spin_target),
                       (self.ent_spin_fov, self.lidar_fov)):
            try:
                ent.delete(0, tk.END)
                ent.insert(0, f'{v:g}')
            except tk.TclError:
                pass
        # 顺手记进配置，点【保存场地参数】就一起存盘（下次开界面自动带上）
        try:
            self.cfg.setdefault('scan', {})['spin'] = {
                'speed_dps': self.spin_speed,
                'target_deg': self.spin_target,
                'sign': self.spin_sign,
                'fov_deg': self.lidar_fov,
            }
            self.cfg.setdefault('lidar', {})['on_car'] = self.lidar_on_car
            self.cfg['lidar']['mount_rel'] = {
                'dx_mm': self.lidar_dx,
                'dy_mm': self.lidar_dy,
                'yaw_deg': self.lidar_dyaw,
            }
        except Exception:
            pass

    def start_spin_scan(self, passive: bool = False):
        """车原地转、雷达边走边扫，把车头看不到的方位补上。

        两种来源：
          · 地图页【④ 旋转扫描】→ 本函数自己发 /cmd_vel，带顶墙检查；
          · 动作序列里的 spin_scan 指令 → passive=True，车由 motion_planner 转，
            这边只攒点云（见 _on_spin_scan_event）。此时不检查墙、不发速度。

        为什么必须转：车体两侧（立柱/机械臂）跟着车一起转，静止时那个扇区
        永远只指向一个方向。转车 = 把这个可见扇区搬到别的朝向，在场地系里
        拼起来才能覆盖全场。几何细节见 spin_scan.py 开头的推导。
        """
        if passive:
            self._start_spin_passive()
            return
        if self.spinning:
            self.stop_spin_scan('手动停止')
            return
        if self.lidar is None:
            messagebox.showinfo('先连雷达', '先点【连接并开始】（没硬件就勾模拟雷达）')
            return
        if self.node.odom is None:
            messagebox.showinfo('没有里程计',
                                '旋转扫描靠车头角把点云放回场地系，现在没收到 /odom。\n'
                                '确认串口/BLE 连着、F407 上电、心跳正常。')
            return
        if self.odom_start[2] is None:
            messagebox.showinfo('先标定车起点',
                                '需要先告诉程序"车现在在场地哪儿"，否则旋转后的点云没有参照。\n'
                                '把车摆到启停区，等界面自动锁存起点（或手动点【车起点 = 当前位姿】）再试。')
            return

        self._read_spin_params()
        rx, ry, yaw0 = self._robot_field()
        yaw0 = float(yaw0)
        lp = self._lidar_pose_field()
        cur_lidar_yaw = float(lp[2])

        # 目标：给了绝对朝向就按最短弧算（正左 180° → 正下 270° 是 +90°），
        # 否则按"总转角"，方向为自动时朝场心。
        target_deg = self.spin_target
        sign = self.spin_sign
        if self.spin_abs is not None:
            sign, target_deg = spin_scan.abs_delta(cur_lidar_yaw, self.spin_abs)
            if target_deg < 0.5:
                messagebox.showinfo(
                    '已经在那了',
                    f'雷达现在就是 {cur_lidar_yaw:+.0f}°，和目标一致，不用转。')
                return
        elif sign == spin_scan.SIGN_AUTO:
            sign = spin_scan.prefer_sign(lp[0], lp[1], lp[2],
                                         self.field.hw, self.field.hh)

        # 顶墙检查：原地转扫过的是外接圆（300mm 车体 → 212mm），
        # 启停区里车中心离墙只有 150mm，直接转会把车头顶到墙上（电机堵转/丢步）。
        need = spin_scan.sweep_radius(self.robot_size)
        have = spin_scan.clearance_mm(self.field.hw, self.field.hh, rx, ry)
        if have < need + 20.0:
            if not messagebox.askyesno(
                    '会顶墙',
                    f'车中心离最近的墙只有 {have:.0f}mm，原地转一圈要扫过 '
                    f'{need:.0f}mm（车体 {self.robot_size:.0f}mm 的外接圆），'
                    f'还差 {need + 20.0 - have:.0f}mm。\n\n'
                    f'在启停区里直接把车转 90° 会顶墙：车拐角顶墙、电机堵转，'
                    f'转不到位还白扫一遍。\n'
                    f'先用车把车往场内开一段，让离墙 ≥ {need + 40.0:.0f}mm 再转。\n\n'
                    f'仍要继续吗？（模拟雷达时随便）'):
                return

        # 收尾用的绝对目标：车头最终场地朝向。SpinScan 判到位后先发 VEL 0，
        # 再发一帧 POSE 到这个角度 —— F407 的 Wz 积分目标总是比实测超前
        # ω/head_kp（45°/s 时约 19°），只发 0 会停过头。
        self.spin_target_field = wrap_deg(yaw0 + sign * target_deg)

        self.spin = spin_scan.SpinScan(self.spin_speed, target_deg, sign)
        self.spin.start(yaw0)

        # 清点云：旋转扫描是从零开始拼一张图，混着旧点分不清哪张是哪张
        self.points = []
        self.raw_points = []
        self.obstacles = []
        self.blocked_cells = set()
        self.plan = None
        self.lst.delete(0, tk.END)

        self.spinning = True
        self.scanning = True
        self.scan_revs_done = 0
        now = time.monotonic()
        self.spin_t0 = now
        # 兜底超时：正常只要 target/speed 秒，给 3 倍 + 6s 的余量
        self.spin_deadline = now + (self.spin_target / max(self.spin_speed, 1.0)
                                    * 3.0 + 6.0)

        # 使能 + 先发一帧 0 速度，确认链路活着（F407 收到 0 不会动）
        self.node.send_enable(True)
        self.node.send_vel(0.0, 0.0, 0.0)
        self._set_status(
            f'旋转扫描开始：{self.spin.summary()}，视野 {self.lidar_fov:.0f}°，'
            + (f'雷达 {cur_lidar_yaw:+.0f}° → {self.spin_abs:+.0f}°'
               if self.spin_abs is not None else f'车头 {yaw0:+.0f}°')
            + '（车原地转，别站雷达视野里）')
        self._need_redraw = True

    def _start_spin_passive(self):
        """动作序列里的 spin_scan：车由 motion_planner 转，这里只负责攒点云。

        不建 SpinScan、不发 /cmd_vel、不做顶墙检查 —— 车在哪、会不会撞是规划
        的事；这里只做"按当拍车头角把回波放到场地系 + 结束时冻结"。
        """
        if self.lidar is None:
            self._set_status('序列里有旋转扫描：雷达没连，这一步只转不扫')
            return
        if self.spinning and not self.spin_passive:
            # 手动按钮正在转，序列又要转：先把手动那段停掉并发 0 速度，
            # 否则两路 /cmd_vel 打架，最后谁停谁赢都说不准。
            self.stop_spin_scan('被动作序列接管')
        if self.node.odom is None:
            # 没有里程计就真的没法落点（不知道车头朝哪），只能干转
            self._set_status('序列里有旋转扫描：没收到 /odom，只转不扫')
            return
        if self.odom_start[2] is None:
            # 没标定车起点也能扫：_robot_field() 会按"车还在起点"算。
            # 台架/原地测试够用；跑图之前记得标定，否则整张图会整体偏。
            self._set_status(
                '未标定车起点：旋转扫描按"车在起点"落位（原地测试可以，跑图前要标定）')
        self.points = []
        self.raw_points = []
        self.obstacles = []
        self.blocked_cells = set()
        self.plan = None
        self.lst.delete(0, tk.END)
        self.spin_passive = True
        self.spinning = True
        self.scanning = True
        self.scan_revs_done = 0
        self._set_status('旋转扫描（动作序列）：边转边攒点云，转完自动冻结…')
        self._need_redraw = True

    def _on_spin_scan_event(self, ev: str):
        """motion_planner 的 /spin_scan 广播：start=开始攒点，done=收工冻结。"""
        if ev == 'start':
            self.start_spin_scan(passive=True)
        elif ev == 'done':
            if not self.spin_passive:
                return
            self.spin_passive = False
            self.spinning = False
            self.scanning = False
            if len(self.points) >= 3:
                self._finish_scan()
            else:
                self._set_status('旋转扫描（动作序列）结束：点太少，不识别')
            # 开局那一次扫完就断开雷达：D6 停转、释放 ttyUSB0，后面整场都不再扫。
            # 点云已经落在 self.points 里，关雷达不影响已建好的地图和后续规划。
            if self.spin_close_after and self.lidar is not None:
                self.stop_lidar()
                self._set_status(
                    f'旋转扫描完成并已断开雷达（{len(self.points)} 点）；'
                    f'本场不再扫描，需要重扫请点【连接并开始】')

    def stop_spin_scan(self, reason: str = '已停止'):
        was = self.spinning
        passive = self.spin_passive
        self.spinning = False
        self.spin_passive = False
        if self.spin is not None:
            self.spin.done = True
        if passive:
            # 车是 motion_planner 在转，本地发 0 速度下一拍就被覆盖，
            # 必须叫停状态机（只发 /motion_stop，不顺手失能整车）。
            try:
                self.node.pub_stop.publish(Bool(data=True))
            except Exception:
                pass
        else:
            try:
                self.node.send_vel(0.0, 0.0, 0.0)
            except Exception:
                pass
        self.scanning = False
        self.spin_target_field = None
        if was:
            tail = '（已叫停动作序列）' if passive else ''
            self._set_status(f'旋转扫描{reason}：收了 {len(self.points)} 个点{tail}')
        self._need_redraw = True

    def _send_spin_final_pose(self):
        """把车头钉到 spin_target_field（场地系）对应的里程计绝对朝向。

        必须在这之前先发过一帧 VEL 0：VEL 帧会清掉 F407 的 PosTarget.Valid，
        先 POSE 后 VEL 等于白发。没标定车起点时不发（没有场地↔里程计换算）。
        """
        if self.spin_target_field is None:
            return False
        if self.odom_start[2] is None or self.node.odom is None:
            return False
        try:
            fx, fy, _ = self._robot_field()
            ox, oy, oth = self._field_to_odom(fx, fy, self.spin_target_field)
        except Exception:  # noqa: BLE001
            return False
        self.node.send_pose(ox, oy, oth)
        return True

    def _spin_tick(self):
        """10Hz 推进（由 _refresh 调）：算角度、发 wz、判完成。"""
        if self.spin_passive:
            return          # 动作序列模式：车由 motion_planner 转，这里不动手
        if not self.spinning or self.spin is None:
            return
        now = time.monotonic()
        dt = now - self.spin_t0
        self.spin_t0 = now
        if dt <= 0.0:
            return

        try:
            yaw = float(self._robot_field()[2])
        except Exception:
            return
        wz_dps, done = self.spin.update(yaw, dt)

        # 卡死保护：1.5s 一点没转就停（IMU 离线时 F407 的航向环不工作，
        # 或者车没使能、被 /cmd_pose 抢了控制权 —— 这时继续发速度只会一直转圈）
        if self.spin.stall_s > 1.5:
            self.stop_spin_scan('中止：车没有转动（IMU 离线 / 未使能 / 被位姿指令占用）')
            return
        if now > self.spin_deadline:
            self.stop_spin_scan('超时中止')
            return

        if done:
            self.scanning = False
            self.spinning = False
            self.node.send_vel(0.0, 0.0, 0.0)
            # 只用 VEL 停会过冲：F407 内部航向目标比实测超前 ω/head_kp。
            # 补一帧 POSE 把目标钉在设定角度上，这里顺便让车滑到准确值。
            posed = self._send_spin_final_pose()
            self.spin_target_field = None
            self._set_status(
                f'旋转扫描完成：{self.spin.summary()}，{len(self.points)} 个点，开始识别'
                + ('（POS 精确收尾）' if posed else ''))
            self._finish_scan()
            return

        self.node.send_vel(0.0, 0.0, math.radians(wz_dps))
        self._set_status(
            f'旋转扫描中：{self.spin.summary()}，剩余 {self.spin.remaining:.0f}° '
            f'｜车头 {yaw:+.0f}° ｜点 {len(self.points)}')


    def detect(self):
        if not self.points:
            self._set_status('还没有点云，先扫一下')
            return
        self.obstacles = mapping.detect_cylinders(self.points, self.cfg, self.field)
        self.lst.delete(0, tk.END)
        n_cyl = 0
        for c in self.obstacles:
            if c['kind'] == 'circle':
                n_cyl += 1
                conf = '' if c.get('r_confident') else ' 半径存疑'
                text = (f'[{self.field.cell_name(c["x"], c["y"])}] 圆柱 '
                        f'{self._odom_xy_str(c["x"], c["y"])} 实测φ{c["r"]*2:.0f}mm '
                        f'n={c["n"]}{conf}')
            else:
                text = (f'[{self.field.cell_name(c["x"], c["y"])}] 障碍 '
                        f'{self._odom_xy_str(c["x"], c["y"])} 尺寸未知 n={c["n"]}')
            self.lst.insert(tk.END, text)

        self.blocked_cells = set()
        skipped = []
        for ob in self.obstacles:
            cr = self.field.cell_at(ob['x'], ob['y'])
            if not cr:
                continue
            if self._is_station_cell(*cr):
                # 工位所在格不封：封了就永远到不了工位。
                skipped.append(self.field.cell_label(*cr))
                continue
            self.blocked_cells.add(cr)
        cells = sorted({self.field.cell_name(c['x'], c['y']) for c in self.obstacles})
        extra = f"（{'、'.join(skipped)} 是工位格，不封锁）" if skipped else ''
        self._set_status(f'识别到 {n_cyl} 个圆柱，共 {len(self.obstacles)} 处障碍；'
                         f'占用格：{"、".join(cells) if cells else "无"}{extra}')
        self._redraw()

    def _is_station_cell(self, c, r):
        """这一格是不是"工位格"——只有**包含工位停车点/工位中心**的格子才算。

        ⚠ 不能用"矩形相交"来判断：原料区（x∈[-300,0]）的矩形会擦到相邻的
        B5（x∈[-675,-225]，重叠 75mm），于是 B5 被当成工位格**永久豁免**，
        里面有障碍也永远不封锁 —— 车就会从 B5 中间穿过去。
        """
        rc = self.field.cell_rect(c, r)
        for z in self.field.work_zones:
            # 停车点所在格：必须豁免，否则永远到不了工位
            ap = z.get('approach')
            if ap and rc.contains(ap[0], ap[1]):
                return True
            # 工位矩形中心所在格也豁免一份。
            # 注意 field.work_zones 的条目只有 name/approach/rect，**没有 x/y**
            zr = z.get('rect')
            if zr is not None and rc.contains((zr.x0 + zr.x1) / 2.0,
                                              (zr.y0 + zr.y1) / 2.0):
                return True
        return False

    # ==================== 规划 ====================

    def _cell_block(self):
        if self.var_strict.get() and self.blocked_cells:
            return self.grid.build_cell_blocked(self.blocked_cells)
        return None

    def _cost_fn(self):
        return mapping.centerline_cost(self.field) if self.var_line.get() else None

    def plan_to_goal(self):
        if self.goal_world is None:
            self._set_status('先在地图上点一下目标点')
            return
        fx, fy, _ = self._robot_field()
        start = self.grid.w2c(fx, fy)
        goal = self.grid.w2c(*self.goal_world)
        self.plan = mapping.plan_path(
            self.grid, self.mask, self.obstacles, start, goal,
            self.field.robot_radius, cell_block=self._cell_block(),
            cost_fn=self._cost_fn(),
            entry_heading_deg=self._robot_field()[2])
        self._last_plan_kind = 'single'
        self._report_plan(self.plan)
        self._redraw()

    def _report_plan(self, plan):
        warn = ''
        if plan.get('goal_blocked'):
            gname = self.field.cell_name(*self.goal_world)
            warn = f'  ⚠ {gname} 本身被封锁，已改到最近的可通行点'
        mc = plan.get('min_clear')
        clear = ('无圆柱障碍' if mc is None or not math.isfinite(mc)
                 else f'最小余量 {mc:.0f}mm')
        if plan['path']:
            self._set_status(f'路径 {len(plan["path"])} 格，{clear} —— {plan["note"]}{warn}')
            self.plan_var.set(
                f'规划：{self._odom_str(*self.goal_world)}  '
                f'[{self.field.cell_name(*self.goal_world)}]  '
                f'{len(self._waypoints(plan["path_world"]))} 个路点  '
                f'{clear}  {plan["note"]}{warn}')
        else:
            sealed = '、'.join(sorted(self.field.cell_label(c, r)
                                      for (c, r) in self.blocked_cells))
            extra = f'（{sealed} 整格封锁，把路断了）' if sealed and self.var_strict.get() else ''
            self._set_status(f'规划失败：{plan["note"]}{extra}')
            self.plan_var.set(f'规划失败：{plan["note"]}{extra}')

    def goto_cell(self):
        s = self.ent_cell.get().strip().upper()
        if len(s) < 2 or not s[0].isalpha() or not s[1:].isdigit():
            self._set_status('格子编号写法：A1 ~ E5')
            return
        col_in = ord(s[0]) - ord('A')
        row_in = int(s[1:]) - 1
        if not (0 <= col_in < self.field.cell_cols and 0 <= row_in < self.field.cell_rows):
            self._set_status(f'超出范围：只有 A1~'
                             f'{chr(ord("A") + self.field.cell_cols - 1)}{self.field.cell_rows}')
            return
        # 视觉格名 → 栅格索引：新坐标系 +x 向左、+y 向下，字母和数字都反着来。
        col = self.field.cell_cols - 1 - col_in
        row = self.field.cell_rows - 1 - row_in
        self.goal_world = self.field.cell_center(col, row)
        self._set_status(f'目标 {self.field.cell_label(col, row)}  '
                         f'{self._odom_str(*self.goal_world)}')
        self.plan_to_goal()

    def goto_odom(self):
        """按固定场地坐标（米）定目标：x 向 +x（左），y 向 +y（下）。"""
        try:
            fx_m = float(self.ent_gx.get())
            fy_m = float(self.ent_gy.get())
        except Exception:
            self._set_status('场地目标按米填，例如 x=0.30 y=1.20')
            return
        fx, fy = fx_m * 1000.0, fy_m * 1000.0
        if not self.field.in_field(fx, fy):
            self._set_status(f'目标 ({fx_m:+.3f}, {fy_m:+.3f}) m 不在场地里')
            return
        self.goal_world = (fx, fy)
        self._set_status(f'目标场地 ({fx_m:+.3f}, {fy_m:+.3f}) m  '
                         f'[场地格 {self.field.cell_name(fx, fy)}]')
        self.plan_to_goal()

    def _replan_soft(self):
        if self.goal_world is not None:
            self.plan_to_goal()
        else:
            self._redraw()

    # ==================== 下发导航（场地 → 里程计） ====================

    def _waypoints(self, path_mm, min_step_mm=15.0):
        """把世界系折线压成少量路点（去重 + 去共线，不切角）。"""
        if not path_mm:
            return []
        ded = [path_mm[0]]
        for p in path_mm[1:]:
            if math.hypot(p[0] - ded[-1][0], p[1] - ded[-1][1]) >= min_step_mm:
                ded.append(p)
        if ded[-1] != path_mm[-1]:
            ded.append(path_mm[-1])
        if len(ded) <= 2:
            return ded
        out = [ded[0]]
        for i in range(1, len(ded) - 1):
            a, b, c = out[-1], ded[i], ded[i + 1]
            abx, aby = b[0] - a[0], b[1] - a[1]
            acx, acy = c[0] - a[0], c[1] - a[1]
            cross = abx * acy - aby * acx
            perp = abs(cross) / max(math.hypot(acx, acy), 1e-9)
            if perp > 5.0:
                out.append(b)
        out.append(ded[-1])
        return out

    def _leg_headings(self, wps, start_deg, fixed_deg):
        """整段路一起定每个航点的车头朝向（不再逐点贪心）。

        约束：航点 i 的车头只能取"i→i+1 这段的行驶方向"或"它 +180°"。
        麦轮正着开、倒着开都比横着开直，但横着开不行，所以只有这两种。
        目标：让 [进场转角 + 各拐点转角 + 到站转成作业朝向] 总和最小。

        为什么不能逐点贪心：每个航点单独挑"离上一段最近"的那一头只是局部最优。
        例：这段路往北，到站要求车头朝北 —— 贪心在起点可能选了"车头朝南
        倒着开"，到站后必须原地掉头 180°；整段一起算就知道该从起点就抬头
        朝北，到站几乎不用转。九点任务实测总转角 1349° → 993°。

        wps: 世界坐标折线；start_deg: 出发时的车头朝向（度）；
        fixed_deg: 到站要摆成的作业朝向（None = 保持最后一段的行驶朝向）。
        返回和 wps 等长的朝向列表（度）。
        """
        n = len(wps)
        start = wrap_deg(start_deg)
        if n == 1:
            return [wrap_deg(fixed_deg) if fixed_deg is not None else start]

        segs = [math.degrees(math.atan2(wps[i + 1][1] - wps[i][1],
                                        wps[i + 1][0] - wps[i][0]))
                for i in range(n - 1)]
        # 每段只有两个候选车头；2 状态 DP 就够了，不用背包/遗传那些
        cand = [[wrap_deg(s), wrap_deg(s + 180.0)] for s in segs]

        # cost[k]：处理到第 i 段、车头取 cand[i][k] 时的最小累计转角
        cost = [abs(wrap_deg(cand[0][0] - start)),
                abs(wrap_deg(cand[0][1] - start))]
        back = []          # back[i][k] = 第 i 段取 k 时，第 i-1 段取的是哪一个
        for i in range(1, n - 1):
            nc, nb = [float('inf'), float('inf')], [0, 0]
            for k in (0, 1):
                for j in (0, 1):
                    c = cost[j] + abs(wrap_deg(cand[i][k] - cand[i - 1][j]))
                    if c < nc[k]:
                        nc[k], nb[k] = c, j
            cost = nc
            back.append(nb)

        if fixed_deg is not None:
            tail = [cost[k] + abs(wrap_deg(fixed_deg - cand[n - 2][k]))
                    for k in (0, 1)]
        else:
            tail = list(cost)      # 没有作业朝向：到站就直接停，不计末段转角
        k = 0 if tail[0] <= tail[1] else 1

        idx = [k]                  # 回溯
        for nb in reversed(back):
            k = nb[k]
            idx.append(k)
        idx.reverse()

        hdgs = [cand[i][idx[i]] for i in range(n - 1)]
        hdgs.append(wrap_deg(fixed_deg) if fixed_deg is not None else hdgs[-1])
        return hdgs

    def _path_commands(self, path_mm, title=None, fixed_yaw_deg=None,
                       start_yaw_deg=None):
        """世界系折线 → motion_planner 的 goto 指令（里程计系，米/度）。

        start_yaw_deg: 出发时的车头朝向（场地系，度）。None = 车当前朝向。
        fixed_yaw_deg: 终点作业朝向（度）。None = 到站后保持最后一段的行驶朝向。

        麦轮能横移，但横着走没有正着走直、更容易打滑。所以改成**不横移**：
        每个拐点先原地把车头（或车尾）摆到下一段的行驶方向，再沿这段只
        前/后直行；走到最后一个航点站定后，才原地转到 fixed_yaw_deg（作业
        朝向）。所有转体都是原地完成，不边走边转。

        每个航点摆车头朝哪一头（正着开 / 倒着开）由 _leg_headings 整段
        DP 决定，不是逐点贪心——逐点贪心会把"进场 90° + 到站掉头 180°"
        这种明显多余的动作留下来。
        """
        wps = self._waypoints(path_mm)
        cmds = []
        if title:
            cmds.append({'cmd': 'comment', 'text': title})
        if not wps:
            return cmds
        if start_yaw_deg is None:
            start_yaw_deg = self._robot_field()[2]
        prev = wrap_deg(start_yaw_deg)
        # 不做横移（麦轮横移漂移大）：每个拐点原地把车头/车尾摆到下一段
        # 行驶方向，再沿段前进或后退；_leg_headings 的 DP 会让整段少掉头。
        hdgs = self._leg_headings(wps, prev, fixed_yaw_deg)

        for i, ((x, y), hdg) in enumerate(zip(wps, hdgs)):
            # 第一个航点就是车现在站的位置、朝向也没变：别再多发一条原地转
            # （段与段的衔接点会重复出现，不跳过的话每段开头都白停一下）
            if i == 0 and len(wps) > 1 and abs(wrap_deg(hdg - prev)) < 2.0:
                continue
            ox, oy, oth = self._field_to_odom(x, y, hdg)
            cmds.append({'cmd': 'goto',
                         'x_m': round(ox, 3),
                         'y_m': round(oy, 3),
                         'yaw_deg': round(math.degrees(oth), 1),
                         'arrive_yaw': True})
        return cmds

    def _planner_missing(self):
        """motion_planner 没起来（/motion_load 无订阅者）时给个明确的提示。"""
        self._set_status('没发现 motion_planner：/motion_load 没有订阅者，指令已发出但可能没人执行')
        messagebox.showerror(
            '没发现 /motion_load 的订阅者',
            '等了 3 秒也没看到 motion_planner 在听 /motion_load。\n'
            '指令已经照发（万一只是发现慢半拍，车还是会动）。\n\n'
            '如果车确实没反应，先在树莓派上跑 scripts/run_car.sh，\n'
            '看到终端里出现“状态机就绪，等待 /motion_load 下发指令序列”再点导航。\n\n'
            '还不行就检查两边网络：上位机启动时要带上树莓派 IP，例如\n'
            'bash scripts/run_gui_pc.sh 10.23.113.193')

    def navigate_plan(self):
        if not self.plan or not self.plan.get('path_world'):
            self._set_status('没有可执行的路径：先点地图或点【③ 规划到目标】')
            return
        if self.node.odom is None:
            messagebox.showwarning('没有里程计',
                                   '还没收到 /odom（F407 没回传），不能导航。\n'
                                   '检查 run_car.sh 和串口连接。')
            return
        if self.odom_start[2] is None:
            messagebox.showwarning(
                '还没标定车起点',
                '里程计 yaw 不是 0，现在没法把场地坐标换算成里程计坐标。\n'
                '把车摆到【车起点】，再点左边【此刻车在车起点 → 标定里程计】。')
            return
        if self.node.robot_status and self.node.robot_status[0] != 1:
            if not messagebox.askyesno(
                    '车还没就绪',
                    f'整车状态是"{self.node.robot_status[0]}"（不是就绪/使能），'
                    f'现在下发导航车也不会动。仍要下发吗？'):
                return
        # 单点导航：每个拐点原地摆正车头（或车尾）对着下一段行驶方向，
        # 到目标再转成作业朝向（不是作业点就保持到达时的朝向）。
        yaw = self._outward_yaw(self.goal_world)
        cmds = self._path_commands(
            self.plan['path_world'],
            f'导航 → {self.field.cell_name(*self.goal_world)} '
            f'{self._odom_str(*self.goal_world)}',
            fixed_yaw_deg=yaw)
        if not self._send_commands(cmds):
            self._planner_missing()
            return
        self._set_status(f'已下发 {len(cmds) - 1} 个路点，motion_planner 接管…')

    # ==================== 任务路线 ====================

    def _fill_mission_list(self):
        if not self.field.mission_route:
            self.mission_info.set('field.json 里没有 mission.route')

    def _node_routes(self):
        """九节点页里每点填的路线名；节点页才是任务的唯一来源。

        必须保留空名字：节点和路线段是 1:1 的，过滤掉空节点会让后面的
        节点动作错位到别的点上。
        """
        return [str(n.get('route', '')).strip() for n in self.nodes]

    def _node_points(self):
        """每个节点的场地坐标（mm）。节点带 x/y（米）覆盖就用自己的，否则按路线名解析。"""
        out = []
        for n in self.nodes:
            x, y = n.get('x'), n.get('y')
            if isinstance(x, (int, float)) and isinstance(y, (int, float)):
                out.append((float(x) * 1000.0, float(y) * 1000.0))
            else:
                try:
                    out.append(self.field.resolve_waypoint(str(n.get('route', '')).strip()))
                except Exception:  # noqa: BLE001
                    out.append(None)
        return out

    def plan_mission(self):
        routes = self._node_routes()
        if not routes and not self.field.mission_route:
            self._set_status('没有任务路线：在【节点动作序列】页填每点对应的路线名')
            return
        # turn_entry_fn：每段起点 = 上一段的作业朝向（车头顺向进场少走一次原地转）；
        # 第 1 段用当前车头朝向
        points = self._node_points() if routes else None
        legs, total = mapping.plan_mission(
            self.field, self.grid, self.mask, self.obstacles,
            routes or self.field.mission_route,
            self.field.robot_radius, cell_block=self._cell_block(),
            cost_fn=self._cost_fn(),
            turn_entry_fn=self._outward_yaw,
            entry_first_deg=self._robot_field()[2],
            route_points=points)
        self.mission_legs = legs
        self.mission_total = total
        self.plan = None
        self._last_plan_kind = 'mission'
        # 作业点要求"机械臂侧朝场地外侧"，把该朝向挂到每段的终点上
        for leg in legs:
            leg["final_yaw"] = self._outward_yaw(leg.get("to_xy"),
                                                 leg.get("to_name"))
        ok = sum(1 for leg in legs if leg['ok'])
        eta = total / max(self.field.mission_speed, 1.0)
        self.mission_info.set(f'{ok}/{len(legs)} 段可通  总长 {total / 1000:.2f} m  '
                              f'约 {eta:.0f} s')
        bad = [f'{i + 1}.{leg["note"]}' for i, leg in enumerate(legs) if not leg['ok']]
        self._set_status(f'全程规划：{ok}/{len(legs)} 段可通，总长 {total / 1000:.2f} m'
                         + (f'；不通：{"；".join(bad)}' if bad else ''))
        self._redraw()

    def _node0_spin_deg(self):
        """节点 1 的动作里 spin_scan 的累计角度（度）。

        发车到格子中心后先执行节点 1 的动作，如果里面有 spin_scan，车头就转过
        一个角度了；第一段路径必须按"转完之后"的朝向算，否则规划会多补一次转身。
        """
        if not self.nodes:
            return 0.0
        total = 0.0
        for act in (self.nodes[0].get('actions') or []):
            if act.get('cmd') != 'spin_scan':
                continue
            try:
                total += float(act.get('deg', 0) or 0)
            except (TypeError, ValueError):
                pass
        return total

    def _append_node_actions(self, cmds, index):
        """把第 index 个节点（0 起）到点后要执行的动作整段拼进指令列表。"""
        if not (0 <= index < len(self.nodes)):
            return
        node = self.nodes[index]
        acts = node.get('actions') or []
        if not acts:
            cmds.append({'cmd': 'comment',
                         'text': f'节点 {index + 1}：{node.get("route", "")}（无动作）'})
            return
        cmds.append({'cmd': 'comment',
                     'text': f'节点 {index + 1}：{node.get("route", "")} 动作 {len(acts)} 条'})
        for act in acts:
            if isinstance(act, dict):
                cmds.append(dict(act))

    def execute_mission(self):
        """底部【执行】在节点页：九点任务 = 走路径 + 每点自己的动作序列。

        指令顺序：
          先去第 1 点 → 第 1 点动作 → 第 1→2 段路径 → 第 2 点动作 → … → 第 9 点动作
        pick/place 的宏展开在 motion_planner 载入时做；vision_pick/align 在
        执行到那一条时启动视觉程序，并用程序输出的 JSON 改目标/插动作。
        序列本身由 _build_mission_commands 组装，【预览完整序列】按钮也用它，
        两种入口看到的内容完全一致。
        """
        cmds, err = self._build_mission_commands()
        if cmds is None:
            messagebox.showwarning('无法生成任务序列', err)
            return

        # ---- 没有里程计 / 起点没标定：只填序列，不下发 ----
        if self.node.odom is None or self.odom_start[2] is None:
            why = '还没收到 /odom' if self.node.odom is None else '车起点还没标定'
            self.commands = [dict(c) for c in cmds]
            self._reload_listbox()
            self._set_status(
                f'{why}：九点任务共 {len(cmds)} 条指令，已填进【动作序列】页查看，'
                f'未下发。接上真车并标定起点后再点【▶ 执行】。')
            return

        if self.node.robot_status and self.node.robot_status[0] != 1:
            if not messagebox.askyesno(
                    '车还没就绪',
                    '整车当前不是就绪/使能状态。点【执行】会先重新使能再下发，'
                    '确认周围安全后继续？'):
                return
        if not self._send_commands(cmds):
            self._planner_missing()
            return
        n_goto = sum(1 for c in cmds if c['cmd'] == 'goto')
        n_act = sum(1 for c in cmds if c['cmd'] not in ('goto', 'comment'))
        self._set_status(
            f'已下发九点任务：{n_goto} 个路点 + {n_act} 个节点动作，motion_planner 接管…')

    def _build_mission_commands(self):
        """把"九点任务"组装成 motion_planner 会收到的完整指令序列
        （路点 goto + 每点动作），只组装、不发送。

        返回 (cmds, None)；组装不了返回 (None, 原因)。
        execute_mission 用它下发，【预览完整序列】用它填进动作序列页检查。
        """
        if not self.nodes:
            return None, '【节点动作序列】页还没有任何节点'
        routes = self._node_routes()
        if len(routes) < 2:
            return None, '至少需要 2 个节点才能组成路线'

        self.plan_mission()
        if not self.mission_legs:
            return None, '全程规划失败（看下方提示）'
        bad = [i for i, leg in enumerate(self.mission_legs) if not leg['ok']]
        if bad:
            return None, (f'第 {",".join(str(i + 1) for i in bad)} 段规划失败'
                          f'（共 {len(self.mission_legs)} 段）。'
                          f'先处理障碍，或在节点页改路线点')

        headings = self._mission_headings()
        cmds = [{'cmd': 'comment',
                 'text': f'九点任务：{len(self.nodes)} 个节点 / {len(self.mission_legs)} 段'}]

        # ---- 启停区发车/停车：45° 斜向平移，不在角上转向 ----
        # 启停区 300×300，原地转车角（对角线半长 212mm）会出界；麦轮可以
        # 车头不动、X/Y 同时走一条 45° 直线。motion_planner 的 goto 在行进段
        # 锁航向，正好就是"斜着平移出去/进来"，不需要新增底盘指令。
        start_pt = self.mission_legs[0]['from_xy']      # START = 启停区中心
        gateway = self._start_gateway_cell(start_pt)
        cur_f = self._robot_field()
        cur = cur_f[:2]
        car_at_start = (gateway is not None
                        and math.hypot(cur[0] - start_pt[0],
                                       cur[1] - start_pt[1]) <= 150.0)

        if car_at_start:
            gname = self.field.cell_name(*gateway)
            # 发车前软重置里程计：车在 START 中心、当前车头朝向 → odom 写成
            # 固定场地坐标。之后所有 goto/规划都直接是场地坐标。
            ix, iy, ith = self._field_to_odom(start_pt[0], start_pt[1], cur_f[2])
            cmds.append({'cmd': 'init',
                         'x_m': round(ix, 3), 'y_m': round(iy, 3),
                         'yaw_deg': round(math.degrees(ith), 1)})
            # 45° 斜向平移出启停区（车头不动，goto 让 X/Y 同时走）
            gx, gy, gth = self._field_to_odom(gateway[0], gateway[1], cur_f[2])
            cmds.append({'cmd': 'comment',
                         'text': f'发车：45° 斜向到 {gname} 中心'})
            cmds.append({'cmd': 'goto',
                         'x_m': round(gx, 3), 'y_m': round(gy, 3),
                         'yaw_deg': round(math.degrees(gth), 1),
                         'arrive_yaw': True})
            # 节点 1 的动作放在"发车到格子中心"之后：开局那句 spin_scan 要的是
            # "先走到 E 中线、再原地转"，放在发车之前就会在启停区角上转（会顶墙）。
            self._append_node_actions(cmds, 0)
            # 节点动作里的 spin_scan 会把车头转走，第一段必须按"转完的朝向"算。
            # 不改的话 DP 还是从出发朝向起算，到 E5 会补一个多余的转身。
            start_yaw = wrap_deg(cur_f[2] + self._node0_spin_deg())
            # 第一段从格子中心重新规划（绕开外圈矩形线）
            leg0 = self.mission_legs[0]
            res = mapping.plan_path(
                self.grid, self.mask, self.obstacles,
                self.grid.w2c(*gateway), self.grid.w2c(*leg0['to_xy']),
                self.field.robot_radius, cell_block=self._cell_block(),
                cost_fn=self._cost_fn(), entry_heading_deg=start_yaw)
            if res['path']:
                cmds += self._path_commands(
                    res['path_world'],
                    f'1. {leg0["from_name"]} → {leg0["to_name"]}',
                    start_yaw_deg=start_yaw,
                    fixed_yaw_deg=leg0.get('final_yaw'))
            else:
                cmds += self._path_commands(
                    leg0['path'], f'1. {leg0["from_name"]} → {leg0["to_name"]}',
                    start_yaw_deg=start_yaw,
                    fixed_yaw_deg=leg0.get('final_yaw'))
            begin_i = 1
        else:
            self._append_node_actions(cmds, 0)
            # 车不在启停区：保持原逻辑（先规划到起点，再按原计划走）
            if math.hypot(cur[0] - start_pt[0], cur[1] - start_pt[1]) > 150.0:
                res = mapping.plan_path(
                    self.grid, self.mask, self.obstacles,
                    self.grid.w2c(*cur), self.grid.w2c(*start_pt),
                    self.field.robot_radius, cell_block=self._cell_block(),
                    cost_fn=self._cost_fn(), entry_heading_deg=cur_f[2])
                if not res['path']:
                    return None, f'从当前位置到第 1 个节点不通：{res["note"]}'
                # 到第 1 个节点时，车头已经摆成第一段出发的朝向
                cmds += self._path_commands(res['path_world'], '先去第 1 个节点',
                                            start_yaw_deg=headings[0])
            begin_i = 0

        last_i = len(self.mission_legs) - 1
        for i in range(begin_i, len(self.mission_legs)):
            leg = self.mission_legs[i]
            title = f'{i + 1}. {leg["from_name"]} → {leg["to_name"]}'
            if (i == last_i and last_i >= 1 and gateway is not None
                    and math.hypot(leg['to_xy'][0] - start_pt[0],
                                   leg['to_xy'][1] - start_pt[1]) < 1.0):
                # 停车：最后一段只开到格子中心，到格子的同时把车头摆成停车
                # 朝向（在开阔车道交汇口转，不进启停区小角再转）
                park_yaw = leg.get('final_yaw')
                res = mapping.plan_path(
                    self.grid, self.mask, self.obstacles,
                    self.grid.w2c(*leg['from_xy']), self.grid.w2c(*gateway),
                    self.field.robot_radius, cell_block=self._cell_block(),
                    cost_fn=self._cost_fn(), entry_heading_deg=headings[i])
                if res['path']:
                    cmds += self._path_commands(
                        res['path_world'], title,
                        start_yaw_deg=headings[i],
                        fixed_yaw_deg=park_yaw)
                # 横移+直行进启停区（不转向）。分解用的朝向必须和车停在格子
                # 中心时的实际朝向一致：final_yaw 对 START 是 None（_outward_yaw
                # 只认 work_zones），此时 _path_commands 会保持最后的行驶朝向，
                # 和 headings[i] 可能差 90° 以上——所以直接回读最后一条 goto
                # 的 yaw_deg，别用假设值。
                actual_yaw = None
                for c in reversed(cmds):
                    if c.get('cmd') == 'goto':
                        actual_yaw = float(c['yaw_deg'])
                        break
                if actual_yaw is None:
                    actual_yaw = headings[i]
                # yaw_deg 是里程计系、位移是场地系，差一个 dq 旋转；分解必须
                # 在同一坐标系里做，否则两个坐标系差 180° 时横移/直行全反。
                actual_yaw = self._odom_to_field_yaw_deg(actual_yaw)
                # 停车：45° 斜向平移回启停区中心（车头保持最后一段的朝向）
                sx, sy, sth = self._field_to_odom(
                    leg['to_xy'][0], leg['to_xy'][1], actual_yaw)
                cmds.append({'cmd': 'comment',
                             'text': '停车：45° 斜向回启停区'})
                cmds.append({'cmd': 'goto',
                             'x_m': round(sx, 3), 'y_m': round(sy, 3),
                             'yaw_deg': round(math.degrees(sth), 1),
                             'arrive_yaw': True})
            else:
                cmds += self._path_commands(
                    leg['path'], title,
                    start_yaw_deg=headings[i],
                    fixed_yaw_deg=leg.get('final_yaw'))
            self._append_node_actions(cmds, i + 1)
        return cmds, None

    def _odom_to_field_yaw_deg(self, yaw_odom_deg):
        """里程计系航向（度）→ 场地系航向。和 _field_to_odom 用同一个 dq，
        保证跨坐标系换算时朝向差恰好抵消。"""
        odeg0 = self.odom_start[2]
        dq_deg = self.robot_start[2] - (odeg0 if odeg0 is not None else 0.0)
        return wrap_deg(yaw_odom_deg + dq_deg)

    def _strafe_move_pair(self, dx_mm, dy_mm, yaw_deg, label):
        """把一段世界系位移拆成"横移 + 直行"两条指令（车体系，**不转向**）。

        用于启停区小范围进出：角上只有 300×300，原地转斜角车角会出界；
        横移+直行对任何目标位移都不用转角度。小于 3cm 的分量省略。
        """
        yaw = math.radians(yaw_deg)
        fwd = dx_mm * math.cos(yaw) + dy_mm * math.sin(yaw)
        lat = -dx_mm * math.sin(yaw) + dy_mm * math.cos(yaw)
        out = []
        if abs(lat) >= 30.0:
            out.append({'cmd': 'strafe', 'dist_m': round(lat / 1000.0, 3)})
        if abs(fwd) >= 30.0:
            out.append({'cmd': 'move', 'dist_m': round(fwd / 1000.0, 3)})
        if out:
            out.insert(0, {'cmd': 'comment',
                           'text': f'{label}（横移{lat:+.0f}mm 行走{fwd:+.0f}mm）'})
        return out

    def _start_gateway_cell(self, zone_xy):
        """启停区发车/停车的斜线接入点：离启停区中心最近的 5×5 格中心。

        启停区1（右上角）→ E5，启停区2（右下角）→ E1。格子中心在外圈车道里，
        和启停区之间是一整片连通灰色车道，斜线不跨黄块。
        """
        best = None
        for r in range(self.field.cell_rows):
            for c in range(self.field.cell_cols):
                p = self.field.cell_center(c, r)
                d = math.hypot(p[0] - zone_xy[0], p[1] - zone_xy[1])
                if best is None or d < best[0]:
                    best = (d, p)
        return best[1] if best else None

    def _preview_mission_sequence(self):
        """【预览完整序列】：把组装好的九点任务（路点 + 每点动作）完整填进
        【动作序列】页，切过去显示，只预览、不发送。检查无误后点底部【▶ 执行】。
        """
        cmds, err = self._build_mission_commands()
        if cmds is None:
            messagebox.showwarning('无法生成任务序列', err)
            return
        self.commands = [dict(c) for c in cmds]
        self._reload_listbox()
        self.nb.select(0)   # 切到【动作序列】页
        n_goto = sum(1 for c in cmds if c['cmd'] == 'goto')
        n_act = sum(1 for c in cmds if c['cmd'] not in ('goto', 'comment'))
        self._set_status(
            f'完整任务序列已填入动作序列页：{n_goto} 个路点 + {n_act} 个动作 '
            f'（只预览未下发；检查无误后点底部【▶ 执行】）')

    # ==================== 模拟执行（没有真车也能看车跑） ====================

    def _play_mission(self):
        """把整条任务路线按固定步长采样成位姿序列，用 tk.after 一步步播放。

        **朝向**：和真车指令一致——用 _leg_headings 整段算出的朝向，每到
        拐点先**原地**把车头（或车尾）摆到下一段行驶方向，再沿这段直着
        开过去；到作业点再原地转成作业朝向（final_yaw）。不会出现横移。

        采样按 60mm 定长沿折线插值：路径大多是一大段直线，共线点被压掉后
        两个航点能隔 500mm 以上，按航点播就是"一步跳半米"。
        """
        if not self.mission_legs:
            self._set_status('先点【规划全程】')
            return

        step_mm = 60.0
        spin_deg = 20.0          # 原地转：每步最多转多少度

        pos, tgt = [], []
        yaw = self._robot_field()[2]

        def spin_to(target):
            """原地转到 target（分成若干步，每步 ≤ spin_deg）。"""
            nonlocal yaw
            d = wrap_deg(target - yaw)
            if abs(d) < 0.05:
                return
            n_spin = max(1, int(abs(d) / spin_deg) + 1)
            for k in range(1, n_spin + 1):
                pos.append(pos[-1] if pos else (0.0, 0.0))
                tgt.append(wrap_deg(yaw + d * k / n_spin))
            yaw = wrap_deg(target)

        for leg in self.mission_legs:
            wps = self._waypoints(leg.get('path') or [], min_step_mm=10.0)
            if not wps:
                continue
            # 段与段的衔接点和上一段终点重合：采样从 step_mm 起跳，
            # 不会在原地多插一步（但这一段本身不能丢）
            if not pos:
                pos.append((float(wps[0][0]), float(wps[0][1])))
                tgt.append(yaw)
            fy = leg.get('final_yaw')
            hdgs = self._leg_headings(wps, yaw, fy)   # 和下发指令同一套朝向
            for k in range(len(wps) - 1):
                x0, y0 = wps[k]
                x1, y1 = wps[k + 1]
                d = math.hypot(x1 - x0, y1 - y0)
                if d <= 1e-6:
                    continue
                spin_to(hdgs[k])                  # 先原地摆正车头/车尾
                t = step_mm
                while t < d:
                    r = t / d
                    pos.append((x0 + (x1 - x0) * r, y0 + (y1 - y0) * r))
                    tgt.append(yaw)
                    t += step_mm
                pos.append((float(x1), float(y1)))
                tgt.append(yaw)
            if fy is not None:
                spin_to(float(fy))                # 到作业点再原地转成作业朝向

        if not pos:
            self._set_status('没有可播放的路径')
            return

        pts = [(pos[k][0], pos[k][1], tgt[k]) for k in range(len(pos))]

        self._stop_play()
        self.play_pts = pts
        self.play_i = 0
        self._set_status(f'模拟执行：{len(pts)} 步 × 130ms ≈ {len(pts) * 0.13:.0f} s')
        self._play_tick()

    def _play_tick(self):
        """每 130ms 走一步。走完自动停。"""
        if not self.play_pts or self.play_i >= len(self.play_pts):
            n = len(self.play_pts or [])
            self._stop_play()
            self._set_status(f'模拟执行结束（走过 {n} 个航点）')
            return
        self.sim_pose = self.play_pts[self.play_i]
        self.play_i += 1
        self._redraw()
        self.play_after = self.root.after(130, self._play_tick)

    def _stop_play(self):
        if self.play_after is not None:
            try:
                self.root.after_cancel(self.play_after)
            except Exception:
                pass
            self.play_after = None
        self.play_pts = None
        self.play_i = 0
        self.sim_pose = None
        self._redraw()

    def _mission_headings(self):
        """每一段路径**出发时**的车头朝向（场地系，度）。

        上一段在作业点已经原地转成本段作业朝向（leg["final_yaw"]），
        这一段就从那个朝向出发；第一段从发车时的车头朝向出发。
        段内拐点由 _path_commands 逐段摆正（车头或车尾对着行驶方向），
        到终点再原地转成本段的 final_yaw。
        """
        yaw = self._robot_field()[2]
        out = []
        for leg in self.mission_legs:
            out.append(yaw)
            fy = leg.get('final_yaw')
            if fy is not None:
                yaw = float(fy)
        return out

    def clear_route(self):
        self.mission_legs = []
        self.mission_total = 0.0
        self.plan = None
        self._last_plan_kind = None
        self.mission_info.set('还没规划')
        self._redraw()

    def clear_scan(self):
        self.raw_points = []
        self.points = []
        self.obstacles = []
        self.blocked_cells = set()
        self.plan = None
        self.scan_revs_done = 0
        self.lst.delete(0, tk.END)
        self._set_status('已清空点云和障碍')
        self._redraw()

    # ==================== 鼠标 ====================

    def on_motion(self, ev):
        self._last_hover = (ev.x, ev.y)
        self._draw_hover(ev.x, ev.y)

    def _clear_hover(self):
        self._last_hover = None
        self.canvas.delete('hover')

    def _draw_hover(self, px, py):
        c = self.canvas
        c.delete('hover')
        w = self._px_to_world(px, py)
        if w is None:
            return
        f = self.field
        x, y = w
        dist = math.hypot(x - f.lidar_x, y - f.lidar_y)
        cell = f.cell_name(x, y)

        c.create_line(px, 0, px, c.winfo_height(), fill='#7a7a7a',
                      dash=(3, 5), tags='hover')
        c.create_line(0, py, c.winfo_width(), py, fill='#7a7a7a',
                      dash=(3, 5), tags='hover')
        c.create_oval(px - 3, py - 3, px + 3, py + 3,
                      outline='#3a3a3a', tags='hover')

        text = (f'{self._odom_str(x, y)}   [{cell}]   '
                f'距雷达 {dist:.0f}mm')
        tid = c.create_text(px + 14, py + 16, text=text, anchor='nw',
                            fill='#1b1b1b', font=('Consolas', 9), tags='hover')
        box = c.bbox(tid)
        if box:
            if box[2] > c.winfo_width() - 4:
                c.coords(tid, px - 14, py + 16)
                c.itemconfig(tid, anchor='ne')
                box = c.bbox(tid)
            if box and box[3] > c.winfo_height() - 4:
                c.coords(tid, px + 14, py - 16)
                c.itemconfig(tid, anchor='nw' if box[2] < c.winfo_width() - 4 else 'ne')
                box = c.bbox(tid)
            if box:
                bg = c.create_rectangle(box[0] - 4, box[1] - 2, box[2] + 4, box[3] + 2,
                                        fill='#fffbe6', outline='#d8d0a0', tags='hover')
                c.tag_lower(bg, tid)

    # ---------- 手动布置障碍（模拟雷达时用） ----------

    def _toggle_obstacle(self, wx, wy):
        """点地图加/删一个圆柱障碍。

        落在已有障碍（半径 + 60mm）以内 = 删掉它；否则在该处加一个。
        障碍直接进 self.obstacles，A* 规划立刻生效。
        """
        r_cyl = float(self.cfg.get("cylinder", {}).get("diameter_mm", 50.0)) / 2.0
        hit = None
        for ob in self.obstacles:
            if math.hypot(wx - ob["x"], wy - ob["y"]) <= r_cyl + 60.0:
                hit = ob
                break
        if hit is not None:
            self.obstacles.remove(hit)
            cells = self._rebuild_blocked_cells()
            self._set_status(f'删除障碍 @ ({hit["x"]:.0f}, {hit["y"]:.0f})，'
                             f'剩 {len(self.obstacles)} 个；'
                             f'整格封锁：{self._cells_text(cells)}')
        else:
            self.obstacles.append({"x": float(wx), "y": float(wy), "r": r_cyl,
                                   "n": 0, "rms": 0.0, "kind": "manual", "dist": 0.0})
            cells = self._rebuild_blocked_cells()
            self._set_status(f'添加障碍 @ ({wx:.0f}, {wy:.0f}) φ{r_cyl * 2:.0f}mm，'
                             f'共 {len(self.obstacles)} 个；'
                             f'整格封锁：{self._cells_text(cells)}')
        self.plan = None
        # 模拟雷达的障碍是构造时拷进去的副本，改了 self.obstacles 要同步过去，
        # 否则新摆的圆柱不会出现在点云里。
        if self.lidar is not None and self.var_sim.get():
            self.lidar.obstacles = self._sim_obstacles()
        self._redraw()

    # ---------- 工位停车点 ----------

    def _set_zone_approach(self, wx, wy):
        """把下拉框选中的工位停车点挪到地图上点的那一点，并立刻写回 field.json。

        改的是 `approach`（规划真正用的点）；`x/y/w/h`（画出来的方框、
        以及"机械臂朝哪"的参考中心）不动。
        """
        name = self.cb_zone.get() if hasattr(self, 'cb_zone') else ''
        if not name:
            self._set_status('先在右边下拉框选一个工位')
            return

        raw = self.cfg.get('work_zones', [])
        idx = next((i for i, z in enumerate(raw) if z.get('name') == name), None)
        if idx is None:
            self._set_status(f'field.json 里没有工位「{name}」')
            return

        px, py = round(float(wx), 1), round(float(wy), 1)
        raw[idx]['approach'] = [px, py]
        # 运行中的 FieldModel 是另一份拷贝，规划用的是它，必须同步
        for z in self.field.work_zones:
            if z.get('name') == name:
                z['approach'] = (px, py)
                break

        self._rebuild_blocked_cells()      # 工位格豁免跟着变
        self.plan = None
        self.mission_legs = []
        self.save_cfg()                    # 直接落盘，免得忘了按【保存场地参数】

        yaw = self._outward_yaw((px, py))
        self._set_status(
            f'「{name}」停车点 → ({px:.0f}, {py:.0f})'
            + (f'，机械臂朝向 {yaw:.0f}°' if yaw is not None else '')
            + '，已写入 field.json；重新点【规划全程】生效')
        self._redraw()

    # ---------- 整格封锁 ----------

    def _cells_text(self, cells):
        if not cells:
            return '无'
        return '、'.join(self.field.cell_label(c, r) for (c, r) in sorted(cells))

    def _rebuild_blocked_cells(self):
        """按当前障碍重算"整格禁行"的 5×5 格。

        规则和 detect() 一致：障碍所在的 450×450 格**整格**不许走，
        但**工位所在格不封**（封了就永远到不了工位）。

        注意：手动布置的障碍也必须走这条路，否则 `blocked_cells` 一直是空的，
        「整格封锁」勾了也不生效 —— 车会从有障碍的那一格中间穿过去。
        """
        cells = set()
        for ob in self.obstacles:
            cr = self.field.cell_at(ob['x'], ob['y'])
            if not cr or self._is_station_cell(*cr):
                continue
            cells.add(cr)
        self.blocked_cells = cells
        return cells

    # ---------- 作业点到达朝向 ----------

    def _outward_yaw(self, xy, name=None):
        """作业点上要求车摆到的场地朝向。

        默认（face 不写）：机械臂侧朝工位外法线 —— 机械臂在车头逆时针 90°
        （车体 +y，车左），所以车头 = 外法线 − 90°：
            外法线   0°(东) → 车头 270°(南) → 车左朝东 ✓
        例外：face="scan"（需要扫码模块侧朝工位时）—— 扫码模块在机械臂对侧（车右），
        要让车右朝工位，车头 = 外法线 + 90°，正好和默认差 180°。
        扫码区目前用默认 arm（云台侧朝工位），见 field.json 的 work_zones。

        xy 不是 work_zones 的 approach 点（或就在场心）就返回 None，不加朝向约束。
        """
        if xy is None:
            return None
        zone = None
        # 优先按路线名找工位：九节点坐标是直接输入的，可能和 field.json 的
        # approach 差几十毫米，不能再靠“点 == approach”来匹配。
        if name:
            for z in self.cfg.get("work_zones", []) or []:
                if z.get("name") == name:
                    zone = z
                    break
        if zone is None:
            for z in self.cfg.get("work_zones", []) or []:
                ap = z.get("approach")
                if ap and math.hypot(xy[0] - ap[0], xy[1] - ap[1]) <= 1.0:
                    zone = z
                    break
        if zone is None:
            return None
        # 机械臂要指向的方向 = 从停车点指向该作业区中心（原料区的停车点偏了
        # x=-150，用"场心外法线"会差 10°，指作业区本身才准）
        dx = float(zone.get("x", 0.0)) - xy[0]
        dy = float(zone.get("y", 0.0)) - xy[1]
        if math.hypot(dx, dy) < 1.0:
            return None
        arm_dir = math.degrees(math.atan2(dy, dx))
        if str(zone.get("face", "arm")) == "scan":
            return wrap_deg(arm_dir + 90.0)   # 扫码模块侧朝工位（车右）
        return wrap_deg(arm_dir - 90.0)       # 机械臂侧朝工位（车左）

    def on_click(self, ev):
        w = self._px_to_world(ev.x, ev.y)
        if w is None:
            return
        if self.var_edit_obs.get():        # 手动布置障碍模式下，点击只改障碍，不设目标
            self._toggle_obstacle(*w)
            return
        if self.var_edit_zone.get():       # 设置工位模式下，点击改该工位的停车点
            self._set_zone_approach(*w)
            return
        if self.var_snap.get():
            cr = self.field.cell_at(*w)
            if cr:
                w = self.field.cell_center(*cr)
        self.goal_world = w
        self._set_status(f'目标 {self._odom_str(*w)}  '
                         f'[场地格 {self.field.cell_name(*w)}]（只规划，'
                         f'点底部【▶ 执行】才动车）')
        self.plan_to_goal()

    # ==================== 绘图 ====================

    def _transform(self):
        cw = max(self.canvas.winfo_width(), 200)
        ch = max(self.canvas.winfo_height(), 200)
        m = 40
        s = min((cw - 2 * m) / self.field.W, (ch - 2 * m) / self.field.H)
        ox = (cw - self.field.W * s) / 2
        oy = (ch - self.field.H * s) / 2
        return s, ox, oy

    def _w2p(self, x, y):
        # 新坐标系：+x 向左、+y 向下；x=0 在画布右侧（启停区1），y=0 在顶部。
        s, ox, oy = self._transform()
        return ox + (self.field.W - x) * s, oy + y * s

    def _px_to_world(self, px, py):
        s, ox, oy = self._transform()
        x = self.field.W - (px - ox) / s
        y = (py - oy) / s
        if not self.field.in_field(x, y):
            return None
        return x, y

    def _redraw(self):
        if not hasattr(self, 'canvas'):
            return
        c = self.canvas
        c.delete('all')
        f = self.field
        s, ox, oy = self._transform()

        def R(r, fill=None, outline=None, width=1):
            p0 = self._w2p(r.x0, r.y1)
            p1 = self._w2p(r.x1, r.y0)
            c.create_rectangle(p0[0], p0[1], p1[0], p1[1],
                               fill=fill, outline=outline, width=width)

        R(mapping.Rect(-f.hw, -f.hh, f.hw, f.hh), fill=C_WHITE,
          outline='#464646', width=2)
        for r in f.connector_rects():
            R(r, fill=C_CONN)
        for r in f.lane_rects:
            R(r, fill=C_LANE)
        for r in f.yellow_rects:
            R(r, fill=C_YELLOW, outline='#ece2ac')
        for z in f.work_zones:
            R(z['rect'], outline='#6e9b6e')
            x, y = self._w2p(z['rect'].x0, z['rect'].y1)
            c.create_text(x + 2, y - 8, text=z['name'], anchor='w', fill='#50734f',
                          font=('', 9))
            ax, ay = self._w2p(*z['approach'])
            c.create_line(ax - 4, ay, ax + 4, ay, fill='#2e9e6b', width=2)
            c.create_line(ax, ay - 4, ax, ay + 4, fill='#2e9e6b', width=2)
        for z in f.start_zones:
            R(z['rect'], fill=C_BLUE)
            x, y = self._w2p(z['cx'], z['cy'])
            c.create_text(x, y, text=z['name'][-1], fill='white',
                          font=('', 11, 'bold'))

        # 九节点坐标（直接输入/覆盖）：和工位 approach 分开画，方便核对。
        if self.nodes:
            for i, pt in enumerate(self._node_points()):
                if not pt:
                    continue
                px, py = self._w2p(*pt)
                c.create_oval(px - 4, py - 4, px + 4, py + 4,
                              outline='#c22a52', width=2)
                c.create_text(px + 6, py - 6, text=str(i + 1), anchor='w',
                              fill='#c22a52', font=('Consolas', 8, 'bold'))

        # 被障碍占住、整格不能通车的格子
        for (cc, rr) in self.blocked_cells:
            r = f.cell_rect(cc, rr)
            p0 = self._w2p(r.x0, r.y1)
            p1 = self._w2p(r.x1, r.y0)
            c.create_rectangle(p0[0], p0[1], p1[0], p1[1],
                               fill=C_CYL, stipple='gray25', outline=C_CYL, width=2)
            c.create_text((p0[0] + p1[0]) / 2, p0[1] + 12,
                          text=f'不通车 {f.cell_mm:.0f}mm', fill='#b3122c',
                          font=('', 9, 'bold'))

        # 5×5 网格
        if self.var_grid.get():
            for x in f.gx:
                p0 = self._w2p(x, f.gy[0]); p1 = self._w2p(x, f.gy[-1])
                c.create_line(p0[0], p0[1], p1[0], p1[1], fill='#b4b4b4', dash=(4, 4))
            for y in f.gy:
                p0 = self._w2p(f.gx[0], y); p1 = self._w2p(f.gx[-1], y)
                c.create_line(p0[0], p0[1], p1[0], p1[1], fill='#b4b4b4', dash=(4, 4))
            for rr in range(f.cell_rows):
                for cc in range(f.cell_cols):
                    px, py = self._w2p(*f.cell_center(cc, rr))
                    c.create_text(px, py, text=f.cell_label(cc, rr), fill='#8a8a8a',
                                  font=('', 9))

        # 雷达点云
        # 启停区内的点：雷达在车内，这里是车体自身回波，不画
        for x, y, *_ in self.points[:4000]:
            if any(z['rect'].contains(x, y) for z in f.start_zones):
                continue
            px, py = self._w2p(x, y)
            c.create_rectangle(px - 1, py - 1, px + 1, py + 1,
                               outline=C_POINT, fill=C_POINT)

        # 单点规划路径
        if self.plan and self.plan.get('path_world'):
            pts = [self._w2p(*q) for q in self.plan['path_world']]
            c.create_line(*[v for p in pts for v in p], fill=C_PATH, width=3)
            for p in (pts[0], pts[-1]):
                c.create_oval(p[0] - 5, p[1] - 5, p[0] + 5, p[1] + 5,
                              fill=C_PATH, outline='')

        # 任务路线
        if self.mission_legs:
            pal = ['#146ede', '#2e9e6b', '#b0601f', '#8e24aa', '#c22a52',
                   '#0b6e8a', '#5a7d1f', '#7a4fbf', '#d08114']
            for i, leg in enumerate(self.mission_legs):
                col = pal[i % len(pal)]
                if leg['path']:
                    pts = [self._w2p(*q) for q in leg['path']]
                    c.create_line(*[v for p in pts for v in p], fill=col, width=3)
                if leg['from_xy']:
                    px, py = self._w2p(*leg['from_xy'])
                    c.create_oval(px - 7, py - 7, px + 7, py + 7,
                                  fill='white', outline=col, width=2)
                    c.create_text(px, py, text=str(i + 1), fill=col,
                                  font=('Consolas', 8, 'bold'))

        # 障碍
        for ob in self.obstacles:
            px, py = self._w2p(ob['x'], ob['y'])
            if ob['kind'] == 'circle':
                conf = ob.get('r_confident')
                r_mm = ob['r'] if conf else mapping._ob_radius(ob)
                r = max(r_mm * s, 3)
                c.create_oval(px - r, py - r, px + r, py + r, outline=C_CYL,
                              width=2, dash=() if conf else (3, 3))
                tag = f'φ{r_mm * 2:.0f}mm' + ('' if conf else '?')
                c.create_text(px + r + 6, py, anchor='w', fill=C_CYL,
                              text=f'{tag} ({ob["x"]:.0f},{ob["y"]:.0f})',
                              font=('', 9))
            else:
                c.create_oval(px - 4, py - 4, px + 4, py + 4,
                              outline=C_BLOB, width=2)

        # 目标点
        if self.goal_world:
            gx, gy = self._w2p(*self.goal_world)
            c.create_line(gx - 8, gy, gx + 8, gy, fill=C_GOAL, width=2)
            c.create_line(gx, gy - 8, gx, gy + 8, fill=C_GOAL, width=2)

        # 车起点（里程计原点对应的场地位置）
        sx, sy = self._w2p(self.robot_start[0], self.robot_start[1])
        c.create_rectangle(sx - 6, sy - 6, sx + 6, sy + 6,
                           outline='#7a4fbf', width=2, dash=(2, 2))
        c.create_text(sx + 9, sy + 8, text='起点', anchor='nw', fill='#7a4fbf', font=('', 8))

        # 车（当前位姿）：优先模拟/真实位姿，离线时按起点画虚线示意。
        # 车体尺寸由 field.json 的 robot.size_mm 决定：
        #   车头 = 车体 +x（前进方向，红色粗边 + 红箭头）
        #   机械臂 + 扫码相机 = 车头逆时针 90°（车体 +y，绿色粗边 + 绿箭头）
        o = self.node.odom
        live = o is not None and self.odom_start[2] is not None
        sim = self.sim_pose is not None
        if sim:
            # 模拟执行：没有真车，按播放出来的位姿画（实线，看起来像真在跑）
            fx, fy, fd = self.sim_pose
            live = True
        elif live:
            fx, fy, fd = self._odom_to_field(*o)
        else:
            # 没有里程计时按"车停在起点"画 —— 离线也能核对车体尺寸和朝向
            fx, fy, fd = self.robot_start

        # 位姿保护：NaN / 场外不能让图标静默消失。
        pose_warn = ''
        try:
            finite = all(math.isfinite(float(v)) for v in (fx, fy, fd))
        except (TypeError, ValueError):
            finite = False
        if not finite:
            fx, fy, fd = self._last_car_pose or self.robot_start
            pose_warn = '车位姿 NaN，画在上一有效位置'
        elif not self.field.in_field(fx, fy):
            pose_warn = (f'车在场外 ({fx / 1000.0:+.2f},{fy / 1000.0:+.2f})m，'
                         f'图标钉在边界')
            fx = min(max(fx, 0.0), self.field.W)
            fy = min(max(fy, 0.0), self.field.H)
        else:
            self._last_car_pose = (fx, fy, fd)
        hf = self.robot_size / 2.0
        ca, sa = math.cos(math.radians(fd)), math.sin(math.radians(fd))

        def _corner(lx, ly):
            """车体坐标(mm) → 画布像素（x 朝车头、y 朝车左）。"""
            return self._w2p(fx + lx * ca - ly * sa,
                             fy + lx * sa + ly * ca)

        c.create_polygon(*[v for p in (_corner(+hf, +hf), _corner(+hf, -hf),
                                       _corner(-hf, -hf), _corner(-hf, +hf))
                           for v in p],
                         fill='#f8bbd0',
                         outline='#ad1457' if live else '#8d8d8d',
                         width=2,
                         dash=() if live else (4, 3))   # 没里程计时画虚线
        # 车头：前边加粗 + 一根短箭头
        c.create_line(*_corner(+hf, +hf), *_corner(+hf, -hf), fill='#ad1457', width=4)
        c.create_line(*_corner(0, 0), *_corner(+hf + 90, 0),
                      fill='#ad1457', width=2, arrow=tk.LAST)
        # 机械臂侧（车左）：绿色粗边 + 绿箭头
        c.create_line(*_corner(+hf, +hf), *_corner(-hf, +hf), fill='#2e7d32', width=4)
        c.create_line(*_corner(0, 0), *_corner(0, +hf + 90),
                      fill='#2e7d32', width=2, arrow=tk.LAST)
        if sim:
            c.create_text(*_corner(0, -hf - 40), text='模拟执行中',
                          fill='#d81b60', font=('', 8))
        elif not live:
            c.create_text(*_corner(0, -hf - 40), text='车（未接车，按起点画）',
                          fill='#8d8d8d', font=('', 8))
        if pose_warn:
            c.create_text(*_corner(0, -hf - 40), text='⚠ ' + pose_warn,
                          fill='#c62828', font=('', 8, 'bold'))

        # 雷达：位置/朝向跟着车走（雷达装在车上时），并画出可见扇区
        lp = self._lidar_pose_field((fx, fy, fd))
        lx, ly = self._w2p(lp[0], lp[1])
        c.create_oval(lx - 5, ly - 5, lx + 5, ly + 5, fill=C_LIDAR, outline='')
        a = math.radians(lp[2])
        c.create_line(lx, ly, lx + 34 * math.cos(a), ly - 34 * math.sin(a),
                      fill=C_LIDAR, width=3, arrow=tk.LAST)
        # 可见扇区：宽度来自【视野°】，画多长只影响观感（不参与识别）
        if self.lidar_fov > 0 and abs(self.lidar_fov - 360.0) > 0.5:
            fov = min(359.0, self.lidar_fov)
            arc = [self._w2p(px, py) for px, py in
                   spin_scan.sector_points(lp, fov, 900.0, 6.0)]
            c.create_polygon(*[v for p in arc for v in p], fill='',
                             outline=C_LIDAR if not self.spinning else '#c62828',
                             width=1, dash=(3, 3) if not self.spinning else ())
            # 扇区中心线（雷达 0 度轴）
            c.create_line(lx, ly, *self._w2p(lp[0] + 500 * math.cos(a),
                                             lp[1] + 500 * math.sin(a)),
                          fill=C_LIDAR, width=1)
            if self.spinning and self.spin is not None:
                c.create_text(lx + 40, ly - 30, anchor='w', fill='#c62828',
                              font=('', 9, 'bold'),
                              text=f'旋转扫描 {self.spin.turned:+.0f}°'
                                   f' / {self.spin.target:.0f}°')

        # 图例 / 比例尺
        c.create_text(10, 10, anchor='nw', fill='#555555',
                      text=f'场地 {f.W:.0f}×{f.H:.0f}mm  十字车道 {f.lane_w:.0f}mm  '
                           f'外圈 {f.ring_w:.0f}mm  '
                           f'{f.cell_cols}×{f.cell_rows} 网格 格边长 {f.cell_mm:.0f}mm  '
                           f'雷达@场地({f.lidar_x:.0f},{f.lidar_y:.0f}) '
                           f'yaw={f.lidar_yaw:.0f}°  '
                           f'点 {len(self.points)}  '
                           f'{"白区可走（整个场地除黄块）" if f.white_drivable else "只走灰色【田】字车道"}',
                      font=('', 9))
        step = self.lidar.step_deg() if self.lidar is not None else None
        if step:
            ok = 0.3 <= step <= 1.2
            c.create_text(10, 26, anchor='nw',
                          fill='#2e7d32' if ok else '#c62828',
                          text=f'帧体检：{step:.2f}°/点  '
                               f'{"正常（≈400 点/圈）" if ok else "异常！角度标度或方向有问题"}',
                          font=('', 8))

        c.create_text(10, c.winfo_height() - 56, anchor='w', fill='#b3122c',
                      text='红格 = 被占住的整个 450mm 格（不是物体尺寸）；'
                           '取消【整格封锁】只按实体 φ 绕行',
                      font=('', 8))
        if self._last_hover:
            self._draw_hover(*self._last_hover)

        bar = 500 * s
        x0, y0 = 14, c.winfo_height() - 22
        c.create_line(x0, y0, x0 + bar, y0, fill='#555555', width=2)
        c.create_text(x0 + bar / 2, y0 - 8, text='500mm', fill='#555555', font=('', 8))

    # ==================== 定时刷新 ====================

    def _update_labels(self):
        o = self.node.odom
        # 断连看门狗：/odom 是 50Hz 发的，超过 1 秒没新消息就认为树莓派掉了
        # （断电 / 掉线 / 串口断）。不加这个判断的话，界面会一直停在上一个坐标，
        # 看着像还连着，其实数据早就不动了。
        t = getattr(self.node, 'odom_t', 0.0)
        age = (time.monotonic() - t) if t else None
        disconnected = (o is not None and age is not None and age > 1.0)

        if disconnected:
            if self.odom_start[2] is not None:
                fx, fy, fd = self._odom_to_field(*o)
                last = f'场地 x={fx / 1000:+.3f}m y={fy / 1000:+.3f}m θ={fd:+.1f}°'
            else:
                last = (f'odom x={o[0]:+.3f}m y={o[1]:+.3f}m '
                        f'θ={math.degrees(o[2]):+.1f}°')
            self.pose_var.set(
                f'⚠ 断连 {age:.1f}s：树莓派断电 / 掉线 / 串口断？'
                f'    最后收到 {last}（这是旧数据，别当现在的位姿用）')
        elif o:
            # 新方案下 odom 就是固定场地坐标：锚点由“发车准备/init”设定，
            # 不再按“车在 (0,0) 附近”自动锁存（启停区2 的 y=2.25 会漏掉）。
            if self.odom_start[2] is not None:
                fx, fy, fd = self._odom_to_field(*o)
                self.pose_var.set(
                    f'场地 x={fx / 1000:+.3f}m y={fy / 1000:+.3f}m θ={fd:+.1f}°    '
                    f'[场地格 {self.field.cell_name(fx, fy)}]')
                self.cal_var.set(
                    f'发车锚点: ({self.odom_start[0]:+.3f}, '
                    f'{self.odom_start[1]:+.3f})m θ={self.odom_start[2]:+.1f}°')
            else:
                self.pose_var.set(
                    f'场地 x={o[0]:+.3f}m y={o[1]:+.3f}m θ={math.degrees(o[2]):+.1f}°    '
                    f'⚠ 未发车准备：在【雷达/地图】页选启停区后点【发车准备】')
        else:
            self.pose_var.set('当前位姿: 未收到 /odom（检查 run_car.sh / 串口）')

        st = f'状态机: {self.node.motion_state or "—"}'
        if disconnected:
            # 状态栏也挂个明显的红字提示，免得只盯着下面那行位姿
            st = '⚠ 树莓派断连（1 秒以上没收到 /odom）    ' + st
        if getattr(self.node, 'task_raw', ''):
            st += f'    任务码: {self.node.task_raw}'
        if self.node.robot_status:
            state, err, mask = self.node.robot_status
            state_name = {0: '未使能', 1: '就绪', 2: '故障'}.get(state, state)
            err_names = [n for bit, n in ((0, '树莓派离线'), (1, '急停'), (2, '电机掉线'))
                         if err & (1 << bit)]
            err_text = f'0x{err:02X}' + (f'（{"、".join(err_names)}）' if err_names else '')
            st += f'    整车: {state_name}  错误={err_text}  电机=0x{mask:02X}'
        self.state_var.set(st)

    def _refresh(self):
        got = self._drain()
        # 动作序列里的旋转扫描：planner 广播 start/done，这边跟着开/停
        ev = getattr(self.node, 'spin_scan_msg', None)
        if ev:
            self.node.spin_scan_msg = None
            self._on_spin_scan_event(ev)
        # 旋转扫描：10Hz 推进（点云由 _drain 按当拍位姿落到场地系）
        self._spin_tick()
        o = self.node.odom
        if o is not None:
            if (self._last_odom is None
                    or abs(o[0] - self._last_odom[0]) > 0.003
                    or abs(o[1] - self._last_odom[1]) > 0.003
                    or abs(o[2] - self._last_odom[2]) > 0.01):
                self._need_redraw = True
        self._last_odom = o
        self._update_labels()
        # 里程计被 calibrate（圆环视觉矫正）重置：把"车起点"锚点做同样的平移，
        # 保持 场地↔里程计 换算不变，否则地图上的车会整体跳一个漂移量。
        shift = self.node.odom_shift
        if shift is not None:
            self.node.odom_shift = None
            self._apply_odom_shift(*shift)
        self._sample_wave()
        self._update_tune_ack()
        # PC 上位机远程调参：消费 vision_node 广播的 Pi 端真实参数
        cfgs = getattr(self.node, 'vision_configs', None)
        if cfgs:
            while True:
                try:
                    _name, _data = cfgs.popitem()
                except KeyError:
                    break
                self._apply_robot_vision_config(_name, _data)
        if hasattr(self, 'gimbal_limit_vars'):
            self._sync_gimbal_limits()
        # 调参：优先用 Pi 的权威存档（f407_bridge 每次上线会自动重放，界面同步成
        # 同一份）。只有 Pi 迟迟没有存档（首次部署 / 还没存过）时，才把本机这套
        # 值推上去，避免一台新 PC 拿默认值把 Pi 调好的参数覆盖掉。
        prof = getattr(self.node, 'tune_profile', None)
        if prof is not None:
            self.node.tune_profile = None
            self._apply_robot_tune_profile(prof)
        online = bool(self.node.online)
        if online and not self._tune_was_online:
            self._tune_online_since = time.monotonic()
        if not online:
            self._tune_online_since = None
        if (online and not self._tune_from_pi
                and self._tune_online_since is not None
                and time.monotonic() - self._tune_online_since > 2.5):
            # 等 2.5s 还不见 Pi 存档：本机有就用本机的（顺带让 Pi 从此存一份）。
            self._send_all_tune()
            self._tune_online_since = None
        self._tune_was_online = online
        if got or self._need_redraw:
            self._redraw()
            self._need_redraw = False
        if self._current_tab_title() == 'PID 调参':
            self._redraw_wave()
        self.root.after(100, self._refresh)

    def close(self):
        # 关窗口时先停雷达（发 D6 停止命令、关串口）。窗口可能已经销毁，
        # 这时改控件会抛 TclError，忽略即可。
        try:
            self.stop_lidar()
        except Exception:
            pass
        if self._tune_after is not None:
            try:
                self.root.after_cancel(self._tune_after)
            except Exception:
                pass
            self._tune_after = None

    # ==================== 动作序列编辑 ====================

    def _task_flat(self):
        '''任务码平铺表：{'b1c1': 4, ...}；没扫到返回 None。'''
        tc = getattr(self.node, 'task_code', None)
        if not tc:
            return None
        flat = {}
        for i, v in enumerate(tc.get('batch1_colors') or []):
            flat[f'b1c{i + 1}'] = v
        for i, v in enumerate(tc.get('batch1_places') or []):
            flat[f'b1p{i + 1}'] = v
        for i, v in enumerate(tc.get('batch2_colors') or []):
            flat[f'b2c{i + 1}'] = v
        for i, v in enumerate(tc.get('batch2_places') or []):
            flat[f'b2p{i + 1}'] = v
        return flat

    def _cmd_text(self, cmd):
        '''显示用：任务码已扫到时把 $b1c1$ 占位符替换成真实值再渲染。'''
        flat = self._task_flat()
        if not flat:
            return cmd_to_text(cmd)
        def res(v):
            if isinstance(v, str):
                m = re.fullmatch(r'\s*\$\s*(\w+)\s*\$\s*', v)
                if m and m.group(1) in flat:
                    return flat[m.group(1)]
            return v
        return cmd_to_text({k: res(v) for k, v in cmd.items()})

    def _reload_listbox(self):
        self.listbox.delete(0, tk.END)
        for c in self.commands:
            self.listbox.insert(tk.END, self._cmd_text(c))

    def import_json(self):
        path = filedialog.askopenfilename(filetypes=[('JSON 文件', '*.json')])
        if not path:
            return
        try:
            with open(path, 'r', encoding='utf-8') as f:
                data = json.load(f)
            cmds = data['commands'] if isinstance(data, dict) else data
            if not isinstance(cmds, list):
                raise ValueError('文件里没有 commands 数组')
            cmds = [c for c in cmds if isinstance(c, dict) and c.get('cmd')]
            if not cmds:
                raise ValueError('文件里没有可用的动作')
        except Exception as e:
            messagebox.showerror('导入失败', str(e))
            return

        # 不再静默覆盖：先问清楚是追加还是替换
        choice = messagebox.askyesnocancel(
            '导入 JSON',
            f'{os.path.basename(path)} 里有 {len(cmds)} 条动作。\n'
            f'当前序列有 {len(self.commands)} 条。\n\n'
            '“是”   → 追加到当前序列末尾\n'
            '“否”   → 替换当前序列（原来的会被清掉）\n'
            '“取消” → 不导入',
            parent=self.root)
        if choice is None:
            return
        if choice:
            self.commands.extend(cmds)
            self._reload_listbox()
            self.listbox.see(tk.END)
            self._set_status(f'已追加 {len(cmds)} 条动作')
        else:
            self.commands = list(cmds)
            self._reload_listbox()
            self.listbox.see(0)
            self._set_status(f'已替换为 {len(cmds)} 条动作')

    def export_json(self):
        path = filedialog.asksaveasfilename(defaultextension='.json',
                                            filetypes=[('JSON 文件', '*.json')])
        if not path:
            return
        try:
            with open(path, 'w', encoding='utf-8') as f:
                json.dump({'commands': self.commands}, f, ensure_ascii=False, indent=2)
            messagebox.showinfo('导出成功', f'已保存到\n{path}')
        except Exception as e:
            messagebox.showerror('导出失败', str(e))

    def run_all(self):
        if not self.commands:
            messagebox.showwarning('空序列', '先添加几条指令')
            return
        if not self._send_commands(self.commands):
            self._planner_missing()


def main():
    rclpy.init()
    node = GuiRosNode()

    root = tk.Tk()
    app = App(root, node)

    # ROS 回调必须独立于 Tk 主循环跑：以前是 root.after(20) 里 spin_once，
    # 地图上有几千个点时 _redraw 一次要上百毫秒，期间 /odom 回调全被堵住。
    # 旋转扫描是"按当拍车头角投影点云"，odom 一陈旧，车转得越快整帧点云被
    # 拧得越多（45°/s 时 100ms = 4.5°，3m 外横向错 235mm），看起来就是拖成
    # 一条线。放独立线程后 odom 保持 50Hz 实时。
    def spin_ros():
        try:
            rclpy.spin(node)
        except Exception:  # noqa: BLE001  关闭时 rclpy 会抛，直接退出线程
            pass

    threading.Thread(target=spin_ros, name='ros-spin', daemon=True).start()

    def on_close():
        try:
            app.close()
        finally:
            try:
                rclpy.shutdown()      # 先关 executor，让 spin 线程退出
            except Exception:  # noqa: BLE001
                pass
            try:
                node.destroy_node()
            except Exception:  # noqa: BLE001
                pass
            root.destroy()

    root.protocol('WM_DELETE_WINDOW', on_close)

    # 收到 SIGTERM/SIGINT 时真的退出。
    # rclpy.init() 会自己装信号处理，但它靠 spin 里检查标志位才生效；这个程序的
    # spin 跑在独立线程里，结果 kill / timeout 都杀不掉，留下一份还在发
    # /motion_load 的幽灵进程，下次再启动就变成两个发布者。
    # 这里改成：收到信号就排一个"关窗"任务回 Tk 主线程，走正常的 on_close 流程。
    def _on_signal(signum, frame):
        root.after(0, on_close)

    for _sig in (signal.SIGTERM, signal.SIGINT):
        signal.signal(_sig, _on_signal)

    root.mainloop()


if __name__ == '__main__':
    main()
