"""calibrate 业务：圆环工位视觉对位 + 里程计重置。

从 ring_fix_node.py 搬过来的核心逻辑：
  1. 每帧跑 RingStationDetector 识别三个圆环；
  2. 检测器给出底盘坐标系下的纠偏量（mm/°）；
  3. PID 把纠偏量变成速度，再换算成"领先当前位姿多少"的 /cmd_pose 小步；
  4. 连续若干帧进容差 → 发 /set_odom 重置里程计，返回 {'ok': True, ...}。

x_m/y_m 的语义：**车体对准后应该处在的里程计坐标**（不是圆环自身的坐标，
也不再叠加对准偏移）。yaw 可选：序列里写 yaw_deg / JSON 里填 align_yaw_deg
就把航向一起锚定，不写则保持当前航向、只修位置。

区别：摄像头和 ROS 节点由 vision_node 提供，本业务不开关摄像头、不创建节点。
"""

from __future__ import annotations

import csv
import dataclasses
import json
import math
import os
import time
from pathlib import Path

# 每次 calibrate 都把控制环的逐帧数据写到这个 CSV（覆盖上一次）。
# 用 scripts/calibrate_pid_analyze.py 离线分析/出调参建议。
# 设环境变量 CALIBRATE_CSV='' 可关闭。
_CSV_PATH = os.environ.get('CALIBRATE_CSV', '/tmp/calibrate_last.csv')
_CSV_HEADER = (
    't', 'usable', 'stable', 'rings', 'hold', 'hold_need', 'moving',
    'cx', 'cy', 'cyaw', 'fx', 'fy', 'fyaw',
    'vx', 'vy', 'vyaw', 'lead_x', 'lead_y', 'lead_yaw',
    'odom_x', 'odom_y', 'odom_yaw_deg',
    'ix', 'iy', 'iyaw', 'dt', 'persp', 'conf', 'resid',
    'remap_ms', 'proc_ms', 'event',
)

from ..business import Business, register


# F407 调参编号（PiComm.h）：位置环 Kp / 转向环 Kp
TUNE_POS_KP = 0x05
TUNE_HEAD_KP = 0x08

# 默认值和 ring_fix_node.py 的 declare_parameter 一致。
# 请求里的 args 可以逐项覆盖（不用改 launch）。
DEFAULTS = {
    # 中间圆环要对到的画面目标像素。None = 用 ring_station_detector.json 的
    # 参考环心（reference_centers_px[1]），不再固定是画面中心。
    'target_x': None,
    'target_y': None,
    # calibrate 自己的画面旋转角（None/空 = 跟随 vision_node 的 cam_rotation）。
    # 旧标定是在摄像头倒装时做的（当时 calibrate 不转图，看的是原始倒像）；
    # 现在摄像头物理转正、color_pick 用 0，但参考环心/纠偏矩阵还是倒像那套，
    # 所以 calibrate 这里要单独填 180 才能和旧标定对齐。和 color_pick 无关。
    'cam_rotation': None,
    'align_yaw_deg': '',          # 空 = 只修位置，不修航向
    # 底盘对位 PID
    'ctrl_kp_xy': 1.0,
    'ctrl_ki_xy': 0.02,
    'ctrl_kd_xy': 0.15,
    'ctrl_kp_yaw': 1.0,
    'ctrl_ki_yaw': 0.0,
    'ctrl_kd_yaw': 0.15,
    'max_xy_speed_m_s': 0.06,
    'max_yaw_speed_deg_s': 15.0,
    # F407 轮速帧是整数 RPM（1 RPM ≈ 4.08 mm/s），位置环输出低于 1 RPM 会被
    # 截成 0，表现为"有目标但车不动"。误差还大于停车阈值时给一个最小速度，
    # 保证轮子真的转起来；进停车阈值后会停，不会持续抖。
    'min_xy_speed_m_s': 0.008,
    'min_yaw_speed_deg_s': 2.0,
    'ctrl_deadband_xy_mm': 0.5,
    'ctrl_deadband_yaw_deg': 0.15,
    'ctrl_deriv_tau': 0.1,
    'ctrl_filter_tau': 0.15,
    # 滞环
    'ctrl_stop_xy_mm': 1.0,
    'ctrl_stop_yaw_deg': 0.35,
    'ctrl_settle_s': 0.2,
    # 速度 → 位姿领先量（兜底值；正常运行时自动跟随 F407 调参页的 0x05/0x08）
    'chassis_pos_kp': 1.5,
    'chassis_heading_kp': 4.0,
    'max_lead_xy_mm': 80.0,
    'max_lead_yaw_deg': 8.0,
    # 收敛 / 超时
    'converge_tol_xy_mm': 2.0,
    'converge_tol_yaw_deg': 0.8,
    'converge_hold_frames': 5,
    'timeout_s': 45.0,
    'require_quality': False,
}


def _f(value, default=0.0) -> float:
    try:
        return float(value)
    except (TypeError, ValueError):
        return float(default)


def _i(value, default=0) -> int:
    try:
        return int(value)
    except (TypeError, ValueError):
        return int(default)


def _b(value, default=False) -> bool:
    if isinstance(value, bool):
        return value
    if isinstance(value, str):
        return value.strip().lower() in ('1', 'true', 'yes', 'on')
    return bool(value)


class _Calibrator:
    """一次圆环矫正的完整状态机（对应 ring_fix 的 _tick / _control_step）。"""

    def __init__(self, ctx, params: dict, detector, map1, map2,
                 ring_target, stop, pid_cls, cam_rotation: int = 0):
        import cv2
        self._cv2 = cv2
        self.ctx = ctx
        self.detector = detector
        self.map1 = map1
        self.map2 = map2
        # 和 color_pick / vision_put 一样：先畸变矫正，再按安装角旋转。
        # 不旋转的话，倒装相机的画面是倒的，ring_station_* 的参考环心/
        # 仿射/透视比全部对不上，表现就是"能看到环但怎么也 STABLE=False"。
        self._rotate = {
            0: None,
            90: cv2.ROTATE_90_CLOCKWISE,
            180: cv2.ROTATE_180,
            270: cv2.ROTATE_90_COUNTERCLOCKWISE,
        }.get(int(cam_rotation))
        self.ring_target = ring_target
        self.stop = stop

        p = params
        self.timeout = _f(p['timeout_s'], 45.0)
        self.require_quality = _b(p['require_quality'], False)
        raw_value = p.get('align_yaw_deg', '')
        raw = '' if raw_value is None else str(raw_value).strip()
        self.align_yaw = math.radians(_f(raw)) if raw else None

        self.max_xy_speed = abs(_f(p['max_xy_speed_m_s'], 0.06)) * 1000.0   # mm/s
        self.max_yaw_speed = abs(_f(p['max_yaw_speed_deg_s'], 15.0))        # °/s
        self.min_xy_speed = abs(_f(p['min_xy_speed_m_s'], 0.008)) * 1000.0  # mm/s
        self.min_yaw_speed = abs(_f(p['min_yaw_speed_deg_s'], 2.0))         # °/s
        self.deadband_xy = abs(_f(p['ctrl_deadband_xy_mm'], 0.5))
        self.deadband_yaw = abs(_f(p['ctrl_deadband_yaw_deg'], 0.15))
        self.filter_tau = max(0.0, _f(p['ctrl_filter_tau'], 0.15))
        self.stop_xy = abs(_f(p['ctrl_stop_xy_mm'], 1.0))
        self.stop_yaw = abs(_f(p['ctrl_stop_yaw_deg'], 0.35))
        self.settle_s = max(0.0, _f(p['ctrl_settle_s'], 0.2))
        self.pos_kp = max(0.1, abs(_f(p['chassis_pos_kp'], 1.5)))
        self.heading_kp = max(0.1, abs(_f(p['chassis_heading_kp'], 2.4)))
        self.max_lead_xy = abs(_f(p['max_lead_xy_mm'], 80.0))
        self.max_lead_yaw = abs(_f(p['max_lead_yaw_deg'], 8.0))
        self.tol_xy = abs(_f(p['converge_tol_xy_mm'], 2.0))
        self.tol_yaw = abs(_f(p['converge_tol_yaw_deg'], 0.8))
        self.hold_need = max(1, _i(p['converge_hold_frames'], 5))

        deriv_tau = _f(p['ctrl_deriv_tau'], 0.1)
        self.pid_x = pid_cls(_f(p['ctrl_kp_xy'], 1.0), _f(p['ctrl_ki_xy'], 0.02),
                             _f(p['ctrl_kd_xy'], 0.15), self.max_xy_speed, deriv_tau)
        self.pid_y = pid_cls(_f(p['ctrl_kp_xy'], 1.0), _f(p['ctrl_ki_xy'], 0.02),
                             _f(p['ctrl_kd_xy'], 0.15), self.max_xy_speed, deriv_tau)
        self.pid_yaw = pid_cls(_f(p['ctrl_kp_yaw'], 1.0), _f(p['ctrl_ki_yaw'], 0.0),
                               _f(p['ctrl_kd_yaw'], 0.15), self.max_yaw_speed, deriv_tau)

        self.hold_frames = 0
        self.last_ctrl_t = 0.0
        self.last_usable_t = 0.0
        self.hold_pose = None
        self.filt = None
        self.filt_t = 0.0
        self.moving = False
        self.anchor_pose = None
        self.settle_until = 0.0
        self.last_diag_t = 0.0
        # 方向保护：起步 1 秒后误差反而变大 50% → 判定纠偏方向反了，立即停车。
        self._move_start_t = 0.0
        self._move_start_mag = 0.0
        self._move_guard_done = False

        # 最近一次 _control_step 的输出（日志用；没控制时保持 None）
        self._last_v = None          # (vx, vy, vyaw)  mm/s, mm/s, °/s
        self._last_lead = None       # (lead_x, lead_y, lead_yaw) mm, mm, °
        self._last_dt = 0.0
        self._last_remap_ms = 0.0    # 畸变矫正+旋转耗时
        self._last_proc_ms = 0.0     # 检测耗时
        self._csv = None
        if _CSV_PATH:
            try:
                self._csv = open(_CSV_PATH, 'w', newline='', encoding='utf-8')
                csv.writer(self._csv).writerow(_CSV_HEADER)
                self._csv.flush()
            except OSError:
                self._csv = None

    # ---------------- 主循环 ----------------

    def run(self) -> dict:
        import rclpy
        started = time.monotonic()
        while True:
            rclpy.spin_once(self.ctx.node, timeout_sec=0.0)
            if self.stop is not None and self.stop():
                self._log_row(started, time.monotonic(), None, False,
                              (None, None, None), 'stopped')
                self._close_csv()
                return {'ok': False, 'reason': 'stopped'}
            now = time.monotonic()
            if now - started > self.timeout:
                self._log_row(started, now, None, False,
                              (None, None, None), 'timeout')
                self._close_csv()
                return {'ok': False,
                        'reason': f'超时（{self.timeout:.0f}s 未对准）'}
            # 本帧的控制输出先清空；_control_step 里执行了才填
            self._last_v = None
            self._last_lead = None
            self._last_dt = 0.0

            ok, frame = self.ctx.camera.read()
            if not ok or frame is None:
                continue
            t_remap = time.monotonic()
            if self.map1 is not None:
                frame = self._cv2.remap(frame, self.map1, self.map2,
                                        self._cv2.INTER_LINEAR)
            if self._rotate is not None:
                frame = self._cv2.rotate(frame, self._rotate)
            t_det = time.monotonic()
            try:
                # calibrate.json 的 require_quality=false：置信度/残差/透视比
                # 只作提示，不拦帧（现场视角固定时透视比可能长期超范围，
                # 但三环几何是好的；旧版 calibrate 也是这么跑的）。
                result = self.detector.detect(
                    frame, require_quality=self.require_quality)
            except Exception:  # noqa: BLE001 - 单帧异常只跳过这一帧
                continue
            t_after = time.monotonic()
            self._last_remap_ms = (t_det - t_remap) * 1000.0
            self._last_proc_ms = (t_after - t_det) * 1000.0

            # 调试预览：调 calibrate 时也能看到检测框/环数和稳定帧进度。
            # 两种情况要画：本机有桌面（imshow），或者浏览器正连着推流。
            # 没人看时连 vis 都不复制，省 CPU。
            want_preview = (not self.ctx.headless) or (
                self.ctx.preview is not None and self.ctx.preview.active())
            if want_preview:
                try:
                    from ring_station_classic import (
                        draw_ring_station_detection,
                    )
                    vis = frame.copy()
                    draw_ring_station_detection(vis, result)
                    self._cv2.putText(
                        vis,
                        f"calibrate  rings={len(result.centers_px)}/3  "
                        f"stable={result.stable}  hold={self.hold_frames}/{self.hold_need}",
                        (16, 180), self._cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                        (0, 255, 255), 2, self._cv2.LINE_AA)
                    if self.ctx.preview is not None:
                        self.ctx.preview(vis)
                    if not self.ctx.headless:
                        self._cv2.imshow('calibrate', vis)
                        self._cv2.waitKey(1)
                except Exception:  # noqa: BLE001 - 预览失败不影响对位
                    pass

            # 控制量要求 result.stable：旧版 calibrate 就是只用稳定帧，车不抖。
            # （之前为了绕开旧 T 检测器"凑不够 stable"的问题把这里放开了，
            #   但换成 classic + legacy 配置后 stable=6 帧/抖动 6px 很容易满足，
            #   放开反而让单帧噪声直接进 PID —— 就是现在车身来回抖的来源。）
            usable = (result.detected and result.stable
                      and len(result.centers_px) == 3
                      and result.correction_body_x_mm is not None
                      and math.isfinite(result.affine_residual))
            converged_frame = usable
            if usable:
                cx_mm = result.correction_body_x_mm
                cy_mm = result.correction_body_y_mm
                cyaw = result.correction_yaw_deg
                self.last_usable_t = now
                fx, fy, fyaw = self._filter(now, cx_mm, cy_mm, cyaw)
                self._update_motion(now, fx, fy, fyaw)

                # 方向保护：起步 1s 后误差反而比起步时大 50% = 纠偏方向反了。
                # 实测反号时 1s 内会从 55mm 涨到 110mm 以上；正常收敛只会变小。
                # 触发时把当前位姿锁成目标并结束本组，避免车一直往外走。
                if (self.moving and not self._move_guard_done
                        and now - self._move_start_t >= 1.0):
                    self._move_guard_done = True
                    mag_now = max(abs(fx), abs(fy))
                    if (self._move_start_mag > 10.0
                            and mag_now > self._move_start_mag * 1.5):
                        odom, _t = self.ctx.node.get_odom()
                        if odom is not None:
                            self.ctx.node.publish_pose(*odom)
                        self.ctx.node.get_logger().error(
                            f'calibrate 纠偏不收敛：误差 '
                            f'{self._move_start_mag:.1f}→{mag_now:.1f}mm，'
                            '疑似方向反了，已停车')
                        self._log_row(started, now, result, usable,
                                      (fx, fy, fyaw), 'reverse_guard')
                        self._close_csv()
                        return {'ok': False,
                                'reason': '纠偏方向相反/不收敛，已停车'}

                if (converged_frame
                        and not self.moving
                        and now >= self.settle_until
                        and max(abs(fx), abs(fy)) <= self.tol_xy
                        and abs(fyaw) <= self.tol_yaw):
                    self.hold_frames += 1
                else:
                    self.hold_frames = 0
                if self.hold_frames >= self.hold_need:
                    self._log_row(started, now, result, usable,
                                  (fx, fy, fyaw), 'converged')
                    self._close_csv()
                    return self._converge()
                if self.moving:
                    self._control_step(now, fx, fy, fyaw)
                elif self.anchor_pose is not None:
                    # 停车阶段按住锁存的锚点位姿，别让位置环松掉
                    self.hold_pose = self.anchor_pose
            else:
                self.hold_frames = 0
                if now - self.last_usable_t > 0.5:
                    for pid in (self.pid_x, self.pid_y, self.pid_yaw):
                        pid.reset()
                    self.last_ctrl_t = 0.0
                    self.filt = None
                    self.moving = False

            # 逐帧存控制环数据，供离线分析（见 scripts/calibrate_pid_analyze.py）
            self._log_row(started, now, result, usable,
                          (fx, fy, fyaw) if usable else (None, None, None),
                          'frame')

            # F407 的位姿目标约 100ms 过期，每拍重发保持位姿
            if self.hold_pose is not None:
                self.ctx.node.publish_pose(*self.hold_pose)

            if now - self.last_diag_t >= 1.0:
                self.last_diag_t = now
                detail = result.detail if result.detected else '未检测到三个圆环'
                if result.detected:
                    persp = getattr(result, 'perspective_ratio', None)
                    conf = getattr(result, 'confidence', None)
                    detail += (f' [透视 {persp:.2f} 置信 {conf:.2f}]'
                               if persp is not None and conf is not None else '')
                self.ctx.node.get_logger().info(
                    f'calibrate {detail} 稳定帧 {self.hold_frames}/{self.hold_need}')

    # ---------------- 日志 ----------------

    def _log_row(self, started, now, result, usable, filt, event):
        """写一行逐帧数据；任何异常都不能影响对位本身。"""
        if self._csv is None:
            return
        fx, fy, fyaw = filt
        cx = cy = cyaw = None
        persp = conf = resid = None
        rings = 0
        stable = False
        if result is not None:
            # classic 版没有 visible_ring_count，用实际检到的圆心数
            rings = getattr(result, 'visible_ring_count', None)
            if rings is None:
                rings = len(getattr(result, 'centers_px', ()) or ())
            rings = int(rings)
            stable = bool(getattr(result, 'stable', False))
            cx = getattr(result, 'correction_body_x_mm', None)
            cy = getattr(result, 'correction_body_y_mm', None)
            cyaw = getattr(result, 'correction_yaw_deg', None)
            persp = getattr(result, 'perspective_ratio', None)
            conf = getattr(result, 'confidence', None)
            resid = getattr(result, 'affine_residual', None)
        vx, vy, vyaw = self._last_v or (None, None, None)
        lx, ly, lyaw = self._last_lead or (None, None, None)
        odom = self.ctx.node.get_odom()[0]
        ox, oy, oyaw = odom if odom is not None else (None, None, None)

        def fnum(v):
            return '' if v is None else f'{float(v):.4f}'

        try:
            csv.writer(self._csv).writerow((
                f'{now - started:.4f}', int(bool(usable)), int(stable), rings,
                self.hold_frames, self.hold_need, int(self.moving),
                fnum(cx), fnum(cy), fnum(cyaw),
                fnum(fx), fnum(fy), fnum(fyaw),
                fnum(vx), fnum(vy), fnum(vyaw),
                fnum(lx), fnum(ly), fnum(lyaw),
                fnum(ox), fnum(oy),
                fnum(None if oyaw is None else math.degrees(oyaw)),
                fnum(self.pid_x.integral), fnum(self.pid_y.integral),
                fnum(self.pid_yaw.integral), f'{self._last_dt:.4f}',
                fnum(persp), fnum(conf), fnum(resid),
                f'{self._last_remap_ms:.2f}', f'{self._last_proc_ms:.2f}', event,
            ))
            self._csv.flush()
        except OSError:
            self._csv = None

    def _close_csv(self):
        if self._csv is not None:
            try:
                self._csv.flush()
                self._csv.close()
            except OSError:
                pass
            self._csv = None

    # ---------------- 伺服 ----------------

    def _filter(self, now, cx_mm, cy_mm, cyaw_deg):
        if self.filt is None:
            self.filt = [cx_mm, cy_mm, cyaw_deg]
            self.filt_t = now
            return cx_mm, cy_mm, cyaw_deg
        dt = min(max(now - self.filt_t, 1e-3), 0.2)
        self.filt_t = now
        alpha = 1.0 if self.filter_tau <= 0.0 else dt / (self.filter_tau + dt)
        for i, value in enumerate((cx_mm, cy_mm, cyaw_deg)):
            self.filt[i] += alpha * (value - self.filt[i])
        return self.filt[0], self.filt[1], self.filt[2]

    def _update_motion(self, now, fx, fy, fyaw):
        mag = max(abs(fx), abs(fy))
        if self.moving:
            if mag <= self.stop_xy and abs(fyaw) <= self.stop_yaw:
                self.moving = False
                odom, _t = self.ctx.node.get_odom()
                self.anchor_pose = odom
                self.settle_until = now + self.settle_s
                for pid in (self.pid_x, self.pid_y, self.pid_yaw):
                    pid.reset()
        elif mag > self.tol_xy or abs(fyaw) > self.tol_yaw:
            self.moving = True
            self.anchor_pose = None
            self.last_ctrl_t = 0.0
            self._move_start_t = now
            self._move_start_mag = mag
            self._move_guard_done = False
            for pid in (self.pid_x, self.pid_y, self.pid_yaw):
                pid.reset()

    def _control_step(self, now, cx_mm, cy_mm, cyaw_deg):
        odom, odom_t = self.ctx.node.get_odom()
        if odom is None or now - odom_t > 0.5:
            return   # 没有新鲜里程计不动车
        if self.last_ctrl_t <= 0.0:
            self.last_ctrl_t = now
            for pid in (self.pid_x, self.pid_y, self.pid_yaw):
                pid.reset()
            return
        dt = min(max(now - self.last_ctrl_t, 1e-3), 0.2)
        self.last_ctrl_t = now

        ex = 0.0 if abs(cx_mm) <= self.deadband_xy else cx_mm
        ey = 0.0 if abs(cy_mm) <= self.deadband_xy else cy_mm
        eyaw = 0.0 if abs(cyaw_deg) <= self.deadband_yaw else cyaw_deg

        vx = self.pid_x.update(ex, dt)          # mm/s（车体系 +x）
        vy = self.pid_y.update(ey, dt)          # mm/s（车体系 +y）
        vyaw = self.pid_yaw.update(eyaw, dt)    # °/s

        speed = math.hypot(vx, vy)
        if speed > self.max_xy_speed and speed > 1e-6:
            scale = self.max_xy_speed / speed
            vx *= scale
            vy *= scale
        vyaw = max(-self.max_yaw_speed, min(self.max_yaw_speed, vyaw))

        # 最小速度：F407 的轮速是整数 RPM（四舍五入到整数），低于 0.5 RPM
        # 会被舍成 0，表现为"有目标但车不动"。但只在误差还明显大于死区时给
        # 这一脚；误差已经在死区附近还给 4mm/s，就会冲过头、来回抖 —— 这正是
        # 末端"原地哆嗦"的来源。阈值取 2 倍死区，让末端由自然 P 输出停车。
        speed = math.hypot(vx, vy)
        if (max(abs(ex), abs(ey)) > 2.0 * self.deadband_xy
                and 1e-6 < speed < self.min_xy_speed):
            scale = self.min_xy_speed / speed
            vx *= scale
            vy *= scale
        if (abs(eyaw) > 2.0 * self.deadband_yaw
                and 1e-6 < abs(vyaw) < self.min_yaw_speed):
            vyaw = math.copysign(self.min_yaw_speed, vyaw)

        # 速度 → 位姿领先量：F407 位置环是纯 P，lead = v / Kp
        lead_x = vx / self.pos_kp
        lead_y = vy / self.pos_kp
        lead = math.hypot(lead_x, lead_y)
        if lead > self.max_lead_xy and lead > 1e-6:
            scale = self.max_lead_xy / lead
            lead_x *= scale
            lead_y *= scale
        lead_yaw = max(-self.max_lead_yaw,
                       min(self.max_lead_yaw, vyaw / self.heading_kp))

        ox, oy, oyaw = odom
        c, s = math.cos(oyaw), math.sin(oyaw)
        tx = ox + (lead_x * c - lead_y * s) / 1000.0
        ty = oy + (lead_x * s + lead_y * c) / 1000.0
        tyaw = oyaw + math.radians(lead_yaw)
        self.hold_pose = (tx, ty, tyaw)
        # 日志用：本拍真正下发的速度/领先量
        self._last_dt = dt
        self._last_v = (vx, vy, vyaw)
        self._last_lead = (lead_x, lead_y, lead_yaw)

    # ---------------- 结束 ----------------

    def _converge(self) -> dict:
        odom, _t = self.ctx.node.get_odom()
        # ring_target 现在就是"车体对准后应该处在的里程计坐标"（不再是圆环
        # 自身的坐标，也不再叠加对准偏移）。操作者填的就是车此刻的实际 odom。
        cx, cy = self.ring_target
        # yaw 可选：align_yaw 非 None（序列里写了 yaw_deg，或 calibrate.json 的
        # align_yaw_deg 非空）就把航向一起锚定；否则沿用当前里程计航向，等价于
        # "只修位置、不动航向"。
        if self.align_yaw is not None:
            cyaw = self.align_yaw
            yaw_note = f'航向锚定 {math.degrees(cyaw):+.1f}°'
        elif odom is not None:
            cyaw = odom[2]
            yaw_note = '航向保持不变'
        else:
            # 收敛都要求有新鲜里程计，这里只是兜底，正常不会走到。
            cyaw = 0.0
            yaw_note = '⚠ 没拿到里程计，航向按 0° 处理'
        self.ctx.node.publish_set_odom(cx, cy, cyaw)
        self.ctx.node.get_logger().info(
            f'圆环对准：里程计重置到 ({cx:.3f}, {cy:.3f}) m，'
            f'yaw={math.degrees(cyaw):+.1f}°（{yaw_note}）')
        return {'ok': True, 'x_m': cx, 'y_m': cy, 'yaw_rad': cyaw,
                'yaw_anchored': self.align_yaw is not None}


@register
class CalibrateBusiness(Business):
    name = 'calibrate'

    def run(self, ctx, args, stop):
        import sys
        vision_dir = str(ctx.vision_dir)
        if vision_dir and vision_dir not in sys.path:
            sys.path.insert(0, vision_dir)

        try:
            rx = float(args['x_m'])
            ry = float(args['y_m'])
        except (KeyError, TypeError, ValueError):
            return {'ok': False,
                    'reason': 'calibrate 需要 x_m / y_m（车体对准后应处的里程计坐标）'}

        # calibrate 需要"三环共线"：用队友的 ring_station_classic（旧版 800 行），
        # 默认配 ring_station_legacy.json（Y 的宽松参数，允许物料遮挡）。
        # 不能再用 ring_station_detector.py —— 那份现在是 T 的单环版。
        from ring_station_classic import (
            RingStationDetector, load_ring_station_config,
        )
        import vision_put_align as vpa

        config_path = Path(args.get('config') or
                           (ctx.vision_dir / 'config' /
                            'calibrate_ring_station.json'))
        try:
            cfg = load_ring_station_config(config_path)
        except Exception as error:  # noqa: BLE001
            return {'ok': False, 'reason': f'圆环配置无效：{error}'}
        if getattr(cfg, 'chassis_image_to_motion', None) is None:
            return {'ok': False,
                    'reason': f'{config_path.name} 缺少纠偏矩阵，无法计算底盘纠偏量'}

        params = dict(DEFAULTS)
        # 上位机『视觉矫正 PID』页写这份文件；每次 calibrate 开始前读一次。
        cfg_path = ctx.vision_dir / 'config' / 'calibrate.json'
        try:
            doc = json.loads(cfg_path.read_text(encoding='utf-8'))
            for key, value in doc.items():
                if key in params:
                    params[key] = value
        except FileNotFoundError:
            pass
        except Exception as error:  # noqa: BLE001 - 配置坏了用默认值继续
            ctx.node.get_logger().warning(
                f'calibrate.json 读取失败（{error}），用默认参数')

        # 动作序列 args 的优先级最高
        for key, value in args.items():
            if key in params:
                params[key] = value

        # 位置/航向环 Kp 不在视觉矫正面板里重复调：优先用 F407 调参页经
        # /tune_state 回传的生效值（0x05 位置环 / 0x08 转向环）；没收到回传
        # （f407_bridge 没起 / 还没下发调参）才用 JSON 里的兜底值。
        params['chassis_pos_kp'] = ctx.node.get_tune(
            TUNE_POS_KP, params['chassis_pos_kp'])
        params['chassis_heading_kp'] = ctx.node.get_tune(
            TUNE_HEAD_KP, params['chassis_heading_kp'])

        # 中间圆环的目标像素：不填就用 detector 配置里的参考环心（不是画面中心）。
        # 做法是把整组参考环心平移同样的量 —— 3 环对位时环号归属固定，
        # 平移不会影响间距/共线判据，只是把"对准位置"从参考点挪到目标点。
        ref = cfg.reference_centers_px
        ref_mid = ref[1]
        target_x = params.get('target_x')
        target_y = params.get('target_y')
        try:
            target_x = (ref_mid[0] if target_x in (None, '')
                        else float(target_x))
            target_y = (ref_mid[1] if target_y in (None, '')
                        else float(target_y))
        except (TypeError, ValueError):
            ctx.node.get_logger().warning(
                f'calibrate target_x/target_y 无效（{target_x!r},{target_y!r}），'
                '用参考环心')
            target_x, target_y = ref_mid
        dx = float(target_x) - ref_mid[0]
        dy = float(target_y) - ref_mid[1]
        if abs(dx) > 0.5 or abs(dy) > 0.5:
            cfg = dataclasses.replace(
                cfg,
                reference_centers_px=tuple(
                    (float(x) + dx, float(y) + dy) for x, y in ref))
            ctx.node.get_logger().info(
                f'calibrate 目标像素（中间环）= ({target_x:.1f}, {target_y:.1f})，'
                f'相对参考环心偏移 ({dx:+.1f}, {dy:+.1f}) px')

        detector = RingStationDetector(cfg)
        map1, map2 = vpa.build_undistort_maps(int(ctx.width), int(ctx.height))

        # calibrate 的画面旋转角：默认跟随 vision_node 的 cam_rotation；
        # 现场换了摄像头方向但不想动 color_pick 时，在 calibrate.json 里单独填。
        rot = params.get('cam_rotation')
        try:
            rot = int(ctx.cam_rotation if rot in (None, '') else rot)
        except (TypeError, ValueError):
            rot = int(ctx.cam_rotation)

        try:
            return _Calibrator(ctx, params, detector, map1, map2,
                               (rx, ry), stop.is_set, vpa.PID,
                               cam_rotation=rot).run()
        finally:
            # 业务结束把预览窗口收掉，否则窗口没人 waitKey 会冻结。
            if not ctx.headless:
                try:
                    import cv2
                    cv2.destroyAllWindows()
                    cv2.waitKey(1)
                except Exception:  # noqa: BLE001
                    pass
