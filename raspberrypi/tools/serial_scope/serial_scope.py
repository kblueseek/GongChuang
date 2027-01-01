#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
串口示波器（工创车调试用）

做三件事：
  1. 从串口收 STM32 发来的二进制调试帧；
  2. 按帧格式拆出 12 个 float；
  3. 实时画成 12 条曲线，能缩放、平移、暂停、导出 CSV。

帧格式和 UniversalCar/Task/DebugTask.c 里发的一致：
  帧头   uint32  0x55AA55AA      （小端字节：AA 55 AA 55）
  数据   12 × float（小端，每个 4 字节）
  帧尾   uint32  0xAA55AA55      （小端字节：55 AA 55 AA）
  一帧 = 4 + 12*4 + 4 = 56 字节

通道名字想改的话，直接改同目录下的 channels.json（第一次运行会自动生成）。

先用 install.sh 装一次，之后在应用列表里点“串口示波器”就能打开。
"""

import argparse
import csv
import json
import random
import subprocess
import sys
import threading
import time
from collections import deque
from pathlib import Path

import numpy as np

from PyQt6 import QtCore, QtGui, QtWidgets
from PyQt6.QtCore import Qt

# ==================== 找自带依赖 ====================
# install.sh 会把 pyqtgraph（纯 Python 包）下载到同目录的 vendor/ 下。
# 必须在 import pyqtgraph 之前把 vendor 加进搜索路径，这样不用动系统 Python。
HERE = Path(__file__).resolve().parent
VENDOR_DIR = HERE / "vendor"
if VENDOR_DIR.is_dir() and str(VENDOR_DIR) not in sys.path:
    sys.path.insert(0, str(VENDOR_DIR))

# pyserial 用来开串口；万一系统里没有，主程序会给出提示而不是直接崩
try:
    import serial
    from serial.tools import list_ports
    HAS_SERIAL = True
except Exception:
    serial = None
    list_ports = None
    HAS_SERIAL = False

# pyqtgraph 负责画曲线。没装时主程序会弹窗告诉用户跑 install.sh
try:
    import pyqtgraph as pg
    HAS_PYQTGRAPH = True
    PYQTGRAPH_ERROR = ""
except Exception as _e:
    pg = None
    HAS_PYQTGRAPH = False
    PYQTGRAPH_ERROR = str(_e)

CHANNELS_FILE = HERE / "channels.json"

# ==================== 帧格式常量 ====================
N_CHANNELS = 12
DEBUG_HEAD = 0x55AA55AA
DEBUG_TAIL = 0xAA55AA55
HEAD_BYTES = DEBUG_HEAD.to_bytes(4, "little")   # AA 55 AA 55
TAIL_BYTES = DEBUG_TAIL.to_bytes(4, "little")   # 55 AA 55 AA
FRAME_LEN = 8 + 4 * N_CHANNELS                  # 56 字节

# ==================== 默认通道名 ====================
# 顺序对应 DebugTask.c 里 DebugData.Value[0..11]
DEFAULT_NAMES = [
    "使能(0/1)",
    "陀螺仪Yaw(°)",
    "OPS原始Yaw(°)",
    "夹爪",
    "左轮位置",
    "右轮位置",
    "云台Yaw(°)",
    "云台升降(°)",
    "云台伸缩(°)",
    "底盘X(m)",
    "底盘Y(m)",
    "收包错误",
]

# 12 条曲线的颜色（深色背景上比较清楚，也尽量互不混淆）
COLORS = [
    "#4FC3F7", "#FFB74D", "#81C784", "#E57373",
    "#BA68C8", "#4DD0E1", "#FFF176", "#F06292",
    "#A1887F", "#90A4AE", "#AED581", "#FF8A65",
]

# 数据最多留 120 秒，再多也没人看，还占内存
KEEP_SECONDS = 120.0


def load_channel_names():
    """读 channels.json 里的通道名；没有就写一份默认的出来，方便以后改。"""
    try:
        if CHANNELS_FILE.exists():
            data = json.loads(CHANNELS_FILE.read_text(encoding="utf-8"))
            names = data.get("names", [])
            if isinstance(names, list) and len(names) == N_CHANNELS:
                return [str(x) for x in names]
    except Exception:
        pass

    # 文件不存在或者格式不对：写一份默认值，用户下次直接改这个文件
    try:
        CHANNELS_FILE.write_text(
            json.dumps({"names": DEFAULT_NAMES}, ensure_ascii=False, indent=2),
            encoding="utf-8",
        )
    except Exception:
        pass
    return list(DEFAULT_NAMES)


def fmt_value(v):
    """把数值变成好读的字符串，太小太大都留合适位数。"""
    if v is None or not np.isfinite(v):
        return "—"
    av = abs(float(v))
    if av >= 100000:
        return f"{v:.3e}"
    if av >= 1000:
        return f"{v:.1f}"
    if av >= 10:
        return f"{v:.2f}"
    return f"{v:.3f}"


# ==================== 串口设备识别 ====================
def list_port_infos():
    """把系统里的串口整理成一张表：设备名、描述、厂商、硬件 ID……"""
    infos = []
    if not HAS_SERIAL:
        return infos
    try:
        for p in list_ports.comports():
            infos.append(
                {
                    "device": p.device,
                    "desc": p.description or "",
                    "manu": p.manufacturer or "",
                    "hwid": p.hwid or "",
                    "serial": p.serial_number or "",
                }
            )
    except Exception:
        pass
    return infos


def port_kind(info):
    """
    从描述里猜这是哪类设备，方便一眼认出 DAPLink 还是 CH340。
    猜错也不要紧，只是界面上多显示一个标签。
    """
    text = " ".join(
        [
            info.get("desc", ""),
            info.get("manu", ""),
            info.get("hwid", ""),
            info.get("device", ""),
        ]
    ).lower()
    if "daplink" in text or "cmsis" in text or "mbed" in text:
        return "DAPLink"
    if "ch340" in text or "ch341" in text:
        return "CH340"
    if "cp210" in text:
        return "CP210x"
    if "ftdi" in text or "ft232" in text or "ft2232" in text:
        return "FTDI"
    if "acm" in text:
        return "CDC/ACM"
    return ""


def is_useful_port(info):
    """
    判断这个串口值不值得放进下拉框。

    Linux 上不管插没插设备，系统都会报出 /dev/ttyS0 ~ ttyS31 这一堆板载串口，
    描述和硬件 ID 都是空的 / n/a。它们不是 USB 设备，列出来只会把真设备淹掉，
    所以默认隐藏；想看完整列表可以点【详情】。
    """
    dev = info["device"]
    if dev.startswith("/dev/ttyS"):
        desc = (info["desc"] or "").strip().lower()
        hwid = (info["hwid"] or "").strip().lower()
        if desc in ("", "n/a", "unknown") and hwid in ("", "n/a", "unknown"):
            return False
    return True


def port_label(info):
    """下拉框里显示的文字：/dev/ttyUSB0 — USB-SERIAL CH340 [CH340]"""
    desc = info["desc"] or "未知设备"
    kind = port_kind(info)
    label = f"{info['device']} — {desc}"
    if kind and kind.lower() not in desc.lower():
        label += f" [{kind}]"
    return label


def port_tooltip(info):
    """鼠标停在下拉框上时显示的详细信息。"""
    return (
        f"设备：{info['device']}\n"
        f"描述：{info['desc'] or '—'}\n"
        f"厂商：{info['manu'] or '—'}\n"
        f"硬件ID：{info['hwid'] or '—'}\n"
        f"序列号：{info['serial'] or '—'}"
    )


def find_usb_debugger():
    """
    用 lsusb 看看 USB 里有没有 DAPLink 之类的调试器。
    注意：DAPLink 的调试口是 HID 设备，不是串口，所以串口列表里可能根本没有它。
    """
    try:
        out = subprocess.run(
            ["lsusb"], capture_output=True, text=True, timeout=3
        ).stdout
    except Exception:
        return []
    hits = []
    for line in out.splitlines():
        low = line.lower()
        if any(k in low for k in ("daplink", "cmsis", "mbed", "st-link", "stlink")):
            hits.append(line.strip())
    return hits


def fmt_bytes(n):
    if n >= 1024 * 1024:
        return f"{n / 1024 / 1024:.1f} MB"
    if n >= 1024:
        return f"{n / 1024:.1f} KB"
    return f"{n} B"


# ==================== 帧解析 ====================
class FrameParser:
    """
    把串口收到的零散字节流切成一帧一帧的 float 数组。

    串口数据可能：开头有垃圾、帧被拆成两半、偶尔丢字节。
    做法：先找帧头，凑够 56 字节再看帧尾；帧尾不对就往后挪 1 字节重新找。
    """

    def __init__(self):
        self.buf = bytearray()
        self.bad_tail = 0   # 帧尾不对的次数（一般是丢字节/错位）
        self.resync = 0     # 为了对齐丢掉的字节数

    def feed(self, data):
        self.buf.extend(data)
        frames = []

        while True:
            i = self.buf.find(HEAD_BYTES)
            if i < 0:
                # 一个帧头都没找到：只留最后 3 个字节，防止帧头正好被切在两个包中间
                if len(self.buf) > 3:
                    self.resync += len(self.buf) - 3
                    del self.buf[:-3]
                break

            if i > 0:
                # 帧头前面都是垃圾，丢掉
                self.resync += i
                del self.buf[:i]

            if len(self.buf) < FRAME_LEN:
                break  # 半帧，等下一批数据

            # 帧尾检查：位置对了才认为这是一帧真数据
            if self.buf[4 + 4 * N_CHANNELS:FRAME_LEN] != TAIL_BYTES:
                self.bad_tail += 1
                del self.buf[0]      # 头可能是假的，往后挪 1 字节重新找
                self.resync += 1
                continue

            vals = np.frombuffer(
                self.buf, dtype="<f4", count=N_CHANNELS, offset=4
            ).astype(np.float64)
            frames.append(vals)
            del self.buf[:FRAME_LEN]

        return frames


# ==================== 数据仓库（读线程写，界面线程读） ====================
class DataStore:
    """
    存最近 KEEP_SECONDS 秒的数据和几个统计值。

    QThread 在后台往里塞，界面定时器在另一边取快照。
    两边都加锁，避免一边塞一边读把 deque 搞坏。
    """

    def __init__(self, keep_seconds=KEEP_SECONDS):
        self._lock = threading.Lock()
        self._t = deque()
        self._v = deque()
        self._keep = keep_seconds
        self._t0 = None      # 第一帧的时间，X 轴永远减它，保证从 0 开始
        self.bytes = 0
        self.frames = 0
        self.bad_tail = 0
        self.resync = 0

    def add_bytes(self, n):
        with self._lock:
            self.bytes += n

    def add_parse_errors(self, bad_tail_delta, resync_delta):
        with self._lock:
            self.bad_tail += bad_tail_delta
            self.resync += resync_delta

    def add_frames(self, t, frames):
        if not frames:
            return
        with self._lock:
            if self._t0 is None:
                self._t0 = t
            for f in frames:
                self._t.append(t)
                self._v.append(f)
            self.frames += len(frames)

            # 只留最近 KEEP_SECONDS 秒
            cutoff = t - self._keep
            while self._t and self._t[0] < cutoff:
                self._t.popleft()
                self._v.popleft()

    def clear(self):
        with self._lock:
            self._t.clear()
            self._v.clear()
            self._t0 = None
            self.bytes = 0
            self.frames = 0
            self.bad_tail = 0
            self.resync = 0

    def snapshot(self):
        """返回 (时间数组, 数值二维数组, 统计字典)。没数据时返回空数组。"""
        with self._lock:
            stats = {
                "bytes": self.bytes,
                "frames": self.frames,
                "bad_tail": self.bad_tail,
                "resync": self.resync,
            }
            if not self._t:
                return (
                    np.empty(0, dtype=np.float64),
                    np.zeros((0, N_CHANNELS), dtype=np.float64),
                    stats,
                )
            t = np.fromiter(self._t, dtype=np.float64) - self._t0
            v = np.array(self._v, dtype=np.float64)
        return t, v, stats


# ==================== 演示模式：造假的 12 路信号 ====================
def demo_signal(t):
    """按照时间 t（秒）生成一组像真车数据一样的信号。"""
    return [
        1.0 if (t % 4.0) < 2.0 else 0.0,                    # 使能：方波
        30.0 * np.sin(2 * np.pi * 0.20 * t),                # 陀螺仪 Yaw
        100.0 * np.sin(2 * np.pi * 0.50 * t)
        + 10.0 * np.sin(2 * np.pi * 7.0 * t),               # PID 输出：带高频抖动
        45.0 + 20.0 * np.sin(2 * np.pi * 0.10 * t),         # 夹爪
        100.0 * np.sin(2 * np.pi * 0.05 * t),               # 左轮位置
        100.0 * np.sin(2 * np.pi * 0.05 * t + 1.0),         # 右轮位置
        90.0 * np.sin(2 * np.pi * 0.30 * t),                # 云台 Yaw
        45.0 + 30.0 * np.sin(2 * np.pi * 0.15 * t),         # 云台升降
        45.0 + 30.0 * np.cos(2 * np.pi * 0.15 * t),         # 云台伸缩
        5.0 * np.sin(2 * np.pi * 2.0 * t),                  # 通道9
        (t * 10.0) % 100.0,                                 # 通道10：锯齿
        random.uniform(-0.2, 0.2),                          # 收包错误：噪声
    ]


# ==================== 后台读串口的线程 ====================
class SerialWorker(QtCore.QThread):
    """
    在后台读串口（不让界面卡住），解析完把数据丢进 DataStore。
    支持两种模式：真串口 / 演示模式。
    """

    state_changed = QtCore.pyqtSignal(str)   # 状态栏文字
    error = QtCore.pyqtSignal(str)           # 出错时给界面看的文字

    def __init__(self, store, port, baud, demo, auto_reconnect, parent=None):
        super().__init__(parent)
        self.store = store
        self.port = port
        self.baud = baud
        self.demo = demo
        self.auto_reconnect = auto_reconnect
        self._stop = threading.Event()

    def stop(self):
        """界面点“断开”或关窗口时调用。"""
        self._stop.set()

    def _wait(self, seconds):
        # 用 Event.wait 代替 time.sleep，这样点断开能马上退出
        self._stop.wait(seconds)

    def run(self):
        try:
            if self.demo:
                self._run_demo()
            else:
                self._run_serial()
        except Exception as e:      # 兜底，别让线程里的异常把程序带崩
            self.error.emit(f"后台线程出错：{e}")
        finally:
            if self._stop.is_set():
                self.state_changed.emit("未连接")

    # ---------- 真串口 ----------
    def _run_serial(self):
        while not self._stop.is_set():
            try:
                ser = serial.Serial(self.port, self.baud, timeout=0.05)
            except Exception as e:
                msg = str(e)
                if "Permission denied" in msg:
                    msg += "（把当前用户加进 dialout 组：sudo usermod -aG dialout $USER，然后重新登录）"
                self.error.emit(f"打开 {self.port} 失败：{msg}")
                if not self.auto_reconnect:
                    self.state_changed.emit("未连接")
                    return
                self.state_changed.emit("打开失败，1 秒后重试…")
                self._wait(1.0)
                continue

            self.state_changed.emit(f"已连接 {self.port} @ {self.baud}")
            parser = FrameParser()
            last_bad = 0
            last_res = 0
            try:
                while not self._stop.is_set():
                    data = ser.read(4096)       # 最多等 50ms 就返回，保证能及时停
                    if not data:
                        continue
                    self.store.add_bytes(len(data))
                    frames = parser.feed(data)
                    if frames:
                        self.store.add_frames(time.monotonic(), frames)
                    if parser.bad_tail != last_bad or parser.resync != last_res:
                        self.store.add_parse_errors(
                            parser.bad_tail - last_bad,
                            parser.resync - last_res,
                        )
                        last_bad, last_res = parser.bad_tail, parser.resync
            except Exception as e:
                self.error.emit(f"串口断开：{e}")
            finally:
                try:
                    ser.close()
                except Exception:
                    pass

            if self._stop.is_set():
                break
            if not self.auto_reconnect:
                self.state_changed.emit("已断开")
                return
            self.state_changed.emit("已断开，1 秒后重连…")
            self._wait(1.0)

    # ---------- 演示模式 ----------
    def _run_demo(self):
        self.state_changed.emit("演示模式（虚拟数据，未连接硬件）")
        parser = FrameParser()
        t0 = time.monotonic()
        next_tick = t0
        last_bad = 0
        last_res = 0

        while not self._stop.is_set():
            now = time.monotonic()
            vals = np.asarray(demo_signal(now - t0), dtype="<f4")
            raw = HEAD_BYTES + vals.tobytes() + TAIL_BYTES

            # 偶尔往数据流里掺几个垃圾字节，顺便验证解析器能自己对齐回来
            if random.random() < 0.01:
                raw = bytes(random.randrange(256) for _ in range(random.randrange(1, 4))) + raw

            frames = parser.feed(raw)
            if frames:
                self.store.add_frames(now, frames)
            self.store.add_bytes(len(raw))
            if parser.bad_tail != last_bad or parser.resync != last_res:
                self.store.add_parse_errors(
                    parser.bad_tail - last_bad, parser.resync - last_res
                )
                last_bad, last_res = parser.bad_tail, parser.resync

            # 固定 100Hz（和 DebugTask 的 10ms 一样）
            next_tick += 0.01
            wait = next_tick - time.monotonic()
            if wait > 0:
                self._stop.wait(wait)
            else:
                next_tick = time.monotonic()   # 电脑太卡追不上就重新对时


# ==================== 主窗口 ====================
class MainWindow(QtWidgets.QMainWindow):
    def __init__(self, start_demo=False, save_settings=True):
        super().__init__()
        self.setWindowTitle("串口示波器 — 工创车调试")
        self.setWindowIcon(QtGui.QIcon(str(HERE / "serial-scope.svg")))
        self.resize(1280, 760)

        # 自检 / 截图这类测试运行时不要写配置，免得污染用户真实设置
        self._save_settings_enabled = save_settings

        self.store = DataStore()
        self.worker = None
        self.paused = False
        self.cursor_on = False
        self._cursor_x = None
        self._value_counter = 0
        self._last_frames = 0
        self._last_stats_time = time.monotonic()
        self._perm_box_shown = False

        self.names = load_channel_names()
        self._port_infos = []
        self._all_port_infos = []
        self._build_ui()
        self._load_settings()

        # 30Hz 刷新界面：够顺滑，又不会把 CPU 吃满
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self._tick)
        self.timer.start(33)

        if start_demo:
            self.demo_check.setChecked(True)

    # ---------- 搭界面 ----------
    def _build_ui(self):
        splitter = QtWidgets.QSplitter(Qt.Orientation.Horizontal)
        self.setCentralWidget(splitter)

        splitter.addWidget(self._build_left_panel())
        splitter.addWidget(self._build_plot())
        splitter.setStretchFactor(0, 0)
        splitter.setStretchFactor(1, 1)
        splitter.setSizes([320, 960])

        # 底部状态栏
        self.state_label = QtWidgets.QLabel("未连接")
        self.stats_label = QtWidgets.QLabel("")
        self.stats_label.setAlignment(
            Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter
        )
        self.statusBar().addWidget(self.state_label, 1)
        self.statusBar().addPermanentWidget(self.stats_label)

    def _build_left_panel(self):
        panel = QtWidgets.QWidget()
        lay = QtWidgets.QVBoxLayout(panel)
        lay.setContentsMargins(8, 8, 8, 8)
        lay.setSpacing(8)

        # ---- 串口 ----
        gb = QtWidgets.QGroupBox("串口")
        g = QtWidgets.QGridLayout(gb)
        g.setVerticalSpacing(6)

        self.port_combo = QtWidgets.QComboBox()
        self.port_combo.setSizeAdjustPolicy(
            QtWidgets.QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon
        )
        self.refresh_btn = QtWidgets.QPushButton("扫描")
        self.refresh_btn.setFixedWidth(52)
        self.refresh_btn.setToolTip("重新搜索串口设备")
        self.refresh_btn.clicked.connect(self.refresh_ports)

        self.info_btn = QtWidgets.QPushButton("详情")
        self.info_btn.setFixedWidth(52)
        self.info_btn.setToolTip("列出所有串口设备，并检查 USB 里有没有 DAPLink")
        self.info_btn.clicked.connect(self._show_device_info)

        self.baud_combo = QtWidgets.QComboBox()
        self.baud_combo.setEditable(True)
        self.baud_combo.addItems(
            ["115200", "9600", "57600", "230400", "460800", "921600"]
        )

        self.demo_check = QtWidgets.QCheckBox("演示模式（无需硬件）")
        self.demo_check.toggled.connect(self._on_demo_toggled)

        self.reconnect_check = QtWidgets.QCheckBox("断线自动重连")

        self.connect_btn = QtWidgets.QPushButton("连接")
        self.connect_btn.setMinimumHeight(34)
        self.connect_btn.clicked.connect(self._toggle_connect)

        g.addWidget(QtWidgets.QLabel("端口"), 0, 0)
        g.addWidget(self.port_combo, 0, 1)
        g.addWidget(self.refresh_btn, 0, 2)
        g.addWidget(QtWidgets.QLabel("波特率"), 1, 0)
        g.addWidget(self.baud_combo, 1, 1)
        g.addWidget(self.info_btn, 1, 2)
        g.addWidget(self.demo_check, 2, 0, 1, 3)
        g.addWidget(self.reconnect_check, 3, 0, 1, 3)
        g.addWidget(self.connect_btn, 4, 0, 1, 3)
        lay.addWidget(gb)

        # ---- 显示 ----
        gb2 = QtWidgets.QGroupBox("显示")
        v = QtWidgets.QVBoxLayout(gb2)
        v.setSpacing(6)

        self.auto_y_check = QtWidgets.QCheckBox("自动缩放 Y 轴")
        self.auto_y_check.setChecked(True)
        self.auto_y_check.toggled.connect(self._on_auto_y)

        self.follow_check = QtWidgets.QCheckBox("跟随最新数据")
        self.follow_check.setChecked(True)

        self.cursor_check = QtWidgets.QCheckBox("光标测量（鼠标位置读数）")
        self.cursor_check.toggled.connect(self._on_cursor_toggled)

        row = QtWidgets.QHBoxLayout()
        row.addWidget(QtWidgets.QLabel("窗口"))
        self.window_spin = QtWidgets.QDoubleSpinBox()
        self.window_spin.setRange(1.0, 120.0)
        self.window_spin.setValue(10.0)
        self.window_spin.setSingleStep(1.0)
        self.window_spin.setSuffix(" 秒")
        row.addWidget(self.window_spin)
        v.addWidget(self.auto_y_check)
        v.addWidget(self.follow_check)
        v.addWidget(self.cursor_check)
        v.addLayout(row)

        self.cursor_label = QtWidgets.QLabel("光标 t = —")
        self.cursor_label.setStyleSheet("color:#9aa7b4;")
        v.addWidget(self.cursor_label)

        btns = QtWidgets.QGridLayout()
        self.pause_btn = QtWidgets.QPushButton("暂停")
        self.pause_btn.setCheckable(True)
        self.pause_btn.toggled.connect(self._on_pause)
        self.clear_btn = QtWidgets.QPushButton("清空")
        self.clear_btn.clicked.connect(self._clear)
        self.fit_btn = QtWidgets.QPushButton("全览")
        self.fit_btn.setToolTip("把 X/Y 都缩放到显示全部数据")
        self.fit_btn.clicked.connect(self._fit_all)
        self.export_btn = QtWidgets.QPushButton("导出 CSV")
        self.export_btn.clicked.connect(self._export_csv)
        btns.addWidget(self.pause_btn, 0, 0)
        btns.addWidget(self.clear_btn, 0, 1)
        btns.addWidget(self.fit_btn, 1, 0)
        btns.addWidget(self.export_btn, 1, 1)
        v.addLayout(btns)
        lay.addWidget(gb2)

        # ---- 通道 ----
        gb3 = QtWidgets.QGroupBox("通道")
        v3 = QtWidgets.QVBoxLayout(gb3)
        v3.setSpacing(4)

        self.tree = QtWidgets.QTreeWidget()
        self.tree.setHeaderLabels(["通道", "值"])
        self.tree.setRootIsDecorated(False)
        self.tree.setUniformRowHeights(True)
        self.tree.setToolTip(
            "勾选=显示/隐藏曲线\n"
            "双击通道名=改名（会存进 channels.json）\n"
            "Ctrl+双击 或 右键=只看这一条"
        )
        # 编辑由双击信号自己触发（见 _on_item_double_clicked），关掉 Qt 的自动编辑
        self.tree.setEditTriggers(
            QtWidgets.QAbstractItemView.EditTrigger.NoEditTriggers
        )
        self.tree.setContextMenuPolicy(Qt.ContextMenuPolicy.CustomContextMenu)
        self.tree.customContextMenuRequested.connect(self._on_tree_menu)
        self.tree.header().setSectionResizeMode(
            0, QtWidgets.QHeaderView.ResizeMode.Stretch
        )
        self.tree.header().setSectionResizeMode(
            1, QtWidgets.QHeaderView.ResizeMode.Fixed
        )
        self.tree.header().resizeSection(1, 86)
        self.tree.itemChanged.connect(self._on_item_changed)
        self.tree.itemDoubleClicked.connect(self._on_item_double_clicked)

        # 往树里塞条目时会触发 itemChanged 信号，这时曲线还没建好，
        # 先屏蔽信号，塞完再打开，避免初始化阶段就调 _on_item_changed
        self.tree.blockSignals(True)
        self.items = []
        for i, name in enumerate(self.names):
            item = QtWidgets.QTreeWidgetItem([name, "—"])
            item.setFlags(
                item.flags()
                | Qt.ItemFlag.ItemIsUserCheckable
                | Qt.ItemFlag.ItemIsEditable
                | Qt.ItemFlag.ItemIsSelectable
                | Qt.ItemFlag.ItemIsEnabled
            )
            item.setCheckState(0, Qt.CheckState.Checked)
            color = QtGui.QColor(COLORS[i % len(COLORS)])
            item.setForeground(0, QtGui.QBrush(color))
            item.setForeground(1, QtGui.QBrush(color))
            item.setTextAlignment(
                1, Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter
            )
            self.tree.addTopLevelItem(item)
            self.items.append(item)
        self.tree.blockSignals(False)

        v3.addWidget(self.tree, 1)

        sel = QtWidgets.QHBoxLayout()
        all_btn = QtWidgets.QPushButton("全选")
        all_btn.clicked.connect(lambda: self._set_all_checked(True))
        none_btn = QtWidgets.QPushButton("全不选")
        none_btn.clicked.connect(lambda: self._set_all_checked(False))
        sel.addWidget(all_btn)
        sel.addWidget(none_btn)
        v3.addLayout(sel)
        lay.addWidget(gb3, 1)

        return panel

    def _build_plot(self):
        pg.setConfigOptions(antialias=True, background="#0b0f14", foreground="#cfd8e3")
        self.plot = pg.PlotWidget(background="#0b0f14")
        self.plot.showGrid(x=True, y=True, alpha=0.22)
        self.plot.setLabel("bottom", "时间", units="s")
        self.plot.setLabel("left", "数值")
        self.plot.setMouseEnabled(x=True, y=True)
        self.plot.getPlotItem().setClipToView(True)
        self.plot.getPlotItem().setDownsampling(auto=True, mode="peak")

        # 12 条曲线先都建好，勾选只是切换显示
        self.curves = []
        for i in range(N_CHANNELS):
            curve = self.plot.getPlotItem().plot(
                pen=pg.mkPen(COLORS[i % len(COLORS)], width=1.4)
            )
            self.curves.append(curve)

        # 光标十字线（默认藏起来）
        self.vline = pg.InfiniteLine(
            angle=90,
            movable=False,
            pen=pg.mkPen("#FFD54F", width=1, style=Qt.PenStyle.DashLine),
        )
        self.hline = pg.InfiniteLine(
            angle=0,
            movable=False,
            pen=pg.mkPen("#FFD54F", width=1, style=Qt.PenStyle.DashLine),
        )
        self.plot.getPlotItem().addItem(self.vline, ignoreBounds=True)
        self.plot.getPlotItem().addItem(self.hline, ignoreBounds=True)
        self.vline.hide()
        self.hline.hide()

        # 鼠标移动 -> 更新光标位置（限速 60Hz，别太频繁）
        self._mouse_proxy = pg.SignalProxy(
            self.plot.scene().sigMouseMoved, rateLimit=60, slot=self._on_mouse_moved
        )

        # 用户手动缩放/拖动时，自动取消“跟随最新”
        self.plot.getViewBox().sigRangeChangedManually.connect(self._on_manual_range)

        # 默认 Y 自动缩放
        self.plot.getViewBox().enableAutoRange(axis=pg.ViewBox.YAxis)
        self.plot.setXRange(0, 10, padding=0)
        return self.plot

    # ---------- 串口相关 ----------
    def refresh_ports(self, silent=False):
        """
        重新扫描串口。

        下拉框里不是只显示 /dev/ttyUSB0，而是带上设备描述（比如 CH340、DAPLink），
        这样插了好几个 USB 设备也能一眼看出来哪个是哪个。
        """
        if not HAS_SERIAL:
            if not silent:
                self.state_label.setText("没装 pyserial，请先运行 install.sh")
            return

        self._all_port_infos = list_port_infos()
        # 只把“像真设备”的串口放进下拉框；ttyS* 这种空端口留给详情窗口
        self._port_infos = [i for i in self._all_port_infos if is_useful_port(i)]
        # USB 串口排前面，板载 ttyS 排后面
        self._port_infos.sort(
            key=lambda i: (i["device"].startswith("/dev/ttyS"), i["device"])
        )
        current = self.port_combo.currentData()

        self.port_combo.blockSignals(True)
        self.port_combo.clear()
        for info in self._port_infos:
            self.port_combo.addItem(port_label(info), info["device"])
            idx = self.port_combo.count() - 1
            self.port_combo.setItemData(
                idx, port_tooltip(info), Qt.ItemDataRole.ToolTipRole
            )
        self.port_combo.blockSignals(False)

        # 一个设备都没有时放个占位项，别让下拉框空着让人猜
        if not self._port_infos:
            self.port_combo.addItem("（没找到串口设备，点【详情】查看）", "")

        # 尽量选回上次用的那个；如果只有一个设备，就直接选上
        idx = self.port_combo.findData(current) if current else -1
        if idx < 0 and len(self._port_infos) == 1:
            idx = 0
        if idx >= 0:
            self.port_combo.setCurrentIndex(idx)

        if not self._port_infos and not silent:
            hidden = len(self._all_port_infos)
            if hidden:
                self.state_label.setText(
                    f"只扫到 {hidden} 个板载 ttyS 端口（不是 USB 设备）。"
                    "USB 线插好了吗？点【详情】看完整列表"
                )
            else:
                self.state_label.setText(
                    "没找到串口设备：线插好了吗？点【详情】可以看 USB 里有没有 DAPLink"
                )

    def _show_device_info(self):
        """弹一个窗口，把系统里所有串口和 USB 调试器列出来，帮用户认设备。"""
        self.refresh_ports(silent=True)
        infos = getattr(self, "_all_port_infos", self._port_infos)
        useful = [i for i in infos if is_useful_port(i)]
        ignored = [i for i in infos if not is_useful_port(i)]

        lines = []
        if useful:
            lines.append(f"找到 {len(useful)} 个 USB / 真实串口设备：")
            for i, info in enumerate(useful, 1):
                kind = port_kind(info)
                head = f"{i}. {info['device']}"
                if kind:
                    head += f"   [{kind}]"
                lines.append("")
                lines.append(head)
                lines.append(f"    描述：{info['desc'] or '—'}")
                lines.append(f"    厂商：{info['manu'] or '—'}")
                lines.append(f"    硬件ID：{info['hwid'] or '—'}")
                if info["serial"]:
                    lines.append(f"    序列号：{info['serial']}")
        else:
            lines.append("没有找到 USB 串口设备。")

        if ignored:
            lines.append("")
            lines.append(
                f"另外还有 {len(ignored)} 个板载串口（{ignored[0]['device']} … "
                f"{ignored[-1]['device']}），没插设备时也存在，一般用不到，已省略。"
            )

        usb_hits = find_usb_debugger()
        lines.append("")
        if usb_hits:
            lines.append("USB 里检测到调试器（这类设备不一定带串口）：")
            for line in usb_hits:
                lines.append(f"  {line}")
        else:
            lines.append("USB 里没看到 DAPLink / CMSIS-DAP / ST-Link 字样。")

        lines.append("")
        lines.append("提示：")
        lines.append("· 有些 DAPLink 只暴露调试口（HID），那就不会出现在串口列表里；")
        lines.append("· 如果上面有 DAPLink 的 ttyACMx，那是它的 CDC 串口：要把 DAPLink 的")
        lines.append("  UART 引脚（TX/RX/GND）接到 F407 的 USART1，才能收到调试帧；")
        lines.append("· 如果只是抓 USART1 波形，用 CH340 / CP210x 这类 USB-TTL 更直接。")

        dlg = QtWidgets.QDialog(self)
        dlg.setWindowTitle("串口设备识别")
        dlg.resize(640, 460)
        lay = QtWidgets.QVBoxLayout(dlg)
        text = QtWidgets.QPlainTextEdit()
        text.setReadOnly(True)
        text.setPlainText("\n".join(lines))
        text.setFont(QtGui.QFontDatabase.systemFont(
            QtGui.QFontDatabase.SystemFont.FixedFont
        ))
        lay.addWidget(text, 1)
        btns = QtWidgets.QDialogButtonBox(
            QtWidgets.QDialogButtonBox.StandardButton.Ok
        )
        btns.accepted.connect(dlg.accept)
        lay.addWidget(btns)
        dlg.exec()

    def _on_demo_toggled(self, on):
        # 演示模式不需要选端口
        for w in (self.port_combo, self.refresh_btn, self.baud_combo):
            w.setEnabled(not on)

    def _toggle_connect(self):
        if self.worker is not None and self.worker.isRunning():
            self._disconnect()
        else:
            self._connect()

    def _connect(self):
        if not HAS_SERIAL and not self.demo_check.isChecked():
            QtWidgets.QMessageBox.warning(
                self, "缺少依赖", "没装 pyserial。先运行 install.sh 再启动。"
            )
            return

        demo = self.demo_check.isChecked()
        # 下拉框显示的是“设备名 — 描述”，真正的端口名存在 userData 里
        port = self.port_combo.currentData() or ""
        port = str(port).strip()
        if not demo and not port:
            QtWidgets.QMessageBox.warning(self, "没选串口", "先选一个串口，或勾选演示模式。")
            return

        try:
            baud = int(self.baud_combo.currentText().strip())
        except ValueError:
            baud = 115200

        self.store.clear()
        self._clear_curves()
        self._perm_box_shown = False

        self.worker = SerialWorker(
            self.store,
            port=port,
            baud=baud,
            demo=demo,
            auto_reconnect=self.reconnect_check.isChecked(),
            parent=self,
        )
        self.worker.state_changed.connect(self._on_worker_state)
        self.worker.error.connect(self._on_worker_error)
        self.worker.finished.connect(self._on_worker_finished)
        self.worker.start()

        self.connect_btn.setText("断开")
        for w in (self.port_combo, self.refresh_btn, self.baud_combo, self.demo_check):
            w.setEnabled(False)
        self._last_frames = 0
        self._last_stats_time = time.monotonic()

    def _disconnect(self):
        if self.worker is not None:
            self.worker.stop()
            self.worker.wait(2000)
            self.worker = None
        self._set_idle_ui()
        self.state_label.setText("未连接")

    def _set_idle_ui(self):
        self.connect_btn.setText("连接")
        self._on_demo_toggled(self.demo_check.isChecked())
        self.demo_check.setEnabled(True)
        self.reconnect_check.setEnabled(True)

    def _on_worker_state(self, text):
        self.state_label.setText(text)

    def _on_worker_error(self, text):
        # 自动重连时可能会连续报错，就别弹窗了，写在状态栏
        self.state_label.setText(text)

        # 权限错误只弹一次，省得重连时一直弹
        if "Permission denied" in text and not self._perm_box_shown:
            self._perm_box_shown = True
            QtWidgets.QMessageBox.warning(
                self,
                "串口权限不够",
                "当前用户不在 dialout 组，没有权限打开串口。\n\n"
                "在终端执行：\n"
                "    sudo usermod -aG dialout $USER\n\n"
                "然后【注销并重新登录】（或重启），组权限才会生效。\n\n"
                "临时验证可以开个终端执行 newgrp dialout，再从那个终端启动本程序。",
            )

    def _on_worker_finished(self):
        # 线程自己结束（比如没开自动重连）时，把界面恢复成“未连接”
        self._set_idle_ui()
        if self.worker is not None and not self.worker.isRunning():
            self.worker = None

    # ---------- 显示相关 ----------
    def _on_auto_y(self, on):
        vb = self.plot.getViewBox()
        if on:
            vb.enableAutoRange(axis=pg.ViewBox.YAxis)
        else:
            vb.disableAutoRange(axis=pg.ViewBox.YAxis)

    def _on_manual_range(self, axes):
        # 用户自己拖动/滚轮缩放以后，就别再强行拉回最新位置了
        if self.follow_check.isChecked():
            self.follow_check.setChecked(False)

    def _on_cursor_toggled(self, on):
        self.cursor_on = on
        self.vline.setVisible(on)
        self.hline.setVisible(on)
        if not on:
            self._cursor_x = None
            self.cursor_label.setText("光标 t = —")

    def _on_mouse_moved(self, evt):
        if not self.cursor_on:
            return
        pos = evt[0]
        if not self.plot.sceneBoundingRect().contains(pos):
            self._cursor_x = None
            self.cursor_label.setText("光标 t = —")
            return
        p = self.plot.getViewBox().mapSceneToView(pos)
        self.vline.setPos(p.x())
        self.hline.setPos(p.y())
        self._cursor_x = p.x()

    def _on_pause(self, on):
        self.paused = on
        self.pause_btn.setText("继续" if on else "暂停")

    def _on_item_changed(self, item, column):
        # 只看第 0 列：这一列既有名字，也有勾选框。改“值”列会触发信号，忽略
        if column != 0:
            return
        i = self.tree.indexOfTopLevelItem(item)
        if i < 0:
            return

        # 1) 名字被改了（双击进去编辑，回车结束）：写回 channels.json
        new_name = item.text(0).strip()
        if not new_name:
            # 不允许空名字，恢复成原来的
            item.setText(0, self.names[i])
        elif new_name != self.names[i]:
            self.names[i] = new_name
            self._save_channel_names()

        # 2) 勾选状态 -> 显示/隐藏对应的曲线
        if hasattr(self, "curves") and i < len(self.curves):
            self.curves[i].setVisible(item.checkState(0) == Qt.CheckState.Checked)

    def _save_channel_names(self):
        """把当前通道名写进 channels.json，下次启动直接读回来。"""
        try:
            CHANNELS_FILE.write_text(
                json.dumps({"names": self.names}, ensure_ascii=False, indent=2),
                encoding="utf-8",
            )
        except Exception as e:
            self.state_label.setText(f"通道名保存失败：{e}")

    def _on_item_double_clicked(self, item, column):
        """双击通道名 = 改名字；按住 Ctrl 双击 = 只看这一条。"""
        if column != 0:
            return
        if (
            QtWidgets.QApplication.keyboardModifiers()
            & Qt.KeyboardModifier.ControlModifier
        ):
            self._solo(item)
        else:
            self.tree.editItem(item, 0)

    def _on_tree_menu(self, pos):
        """右键菜单：只看这一条 / 显示全部 / 重命名。"""
        item = self.tree.itemAt(pos)
        if item is None:
            return
        menu = QtWidgets.QMenu(self)
        act_solo = menu.addAction("只看这一条")
        act_all = menu.addAction("显示全部")
        menu.addSeparator()
        act_rename = menu.addAction("重命名")
        chosen = menu.exec(self.tree.viewport().mapToGlobal(pos))
        if chosen is act_solo:
            self._solo(item)
        elif chosen is act_all:
            self._set_all_checked(True)
        elif chosen is act_rename:
            self.tree.editItem(item, 0)

    def _solo(self, item):
        """只显示这一条；如果本来就只看这一条，就恢复全部。"""
        i = self.tree.indexOfTopLevelItem(item)
        if i < 0:
            return
        checked = [
            j
            for j in range(self.tree.topLevelItemCount())
            if self.tree.topLevelItem(j).checkState(0) == Qt.CheckState.Checked
        ]
        if checked == [i]:
            self._set_all_checked(True)
        else:
            for j in range(self.tree.topLevelItemCount()):
                self.tree.topLevelItem(j).setCheckState(
                    0, Qt.CheckState.Checked if j == i else Qt.CheckState.Unchecked
                )

    def _set_all_checked(self, checked):
        state = Qt.CheckState.Checked if checked else Qt.CheckState.Unchecked
        for j in range(self.tree.topLevelItemCount()):
            self.tree.topLevelItem(j).setCheckState(0, state)

    def _clear_curves(self):
        for c in self.curves:
            c.setData([], [])
        for it in self.items:
            it.setText(1, "—")
        self.cursor_label.setText("光标 t = —")

    def _clear(self):
        self.store.clear()
        self._clear_curves()
        self._last_frames = 0
        self._last_stats_time = time.monotonic()
        self.plot.setXRange(0, self.window_spin.value(), padding=0)

    def _fit_all(self):
        self.follow_check.setChecked(False)
        self.plot.autoRange()

    def _export_csv(self):
        t, v, _ = self.store.snapshot()
        if len(t) == 0:
            QtWidgets.QMessageBox.information(self, "没有数据", "现在还没收到任何数据。")
            return

        default = str(
            Path.home() / f"serial_{time.strftime('%Y%m%d_%H%M%S')}.csv"
        )
        path, _ = QtWidgets.QFileDialog.getSaveFileName(
            self, "导出 CSV", default, "CSV 文件 (*.csv)"
        )
        if not path:
            return
        try:
            # utf-8-sig：这样用 Excel 打开中文列名不会乱码
            with open(path, "w", newline="", encoding="utf-8-sig") as f:
                w = csv.writer(f)
                w.writerow(["时间(s)"] + self.names)
                for i in range(len(t)):
                    w.writerow(
                        [f"{t[i]:.4f}"]
                        + [f"{v[i, j]:.6g}" for j in range(N_CHANNELS)]
                    )
            self.state_label.setText(f"已导出：{path}")
        except Exception as e:
            QtWidgets.QMessageBox.warning(self, "导出失败", str(e))

    # ---------- 定时刷新 ----------
    def _tick(self):
        now = time.monotonic()
        t, v, stats = self.store.snapshot()

        if len(t) >= 1 and not self.paused:
            for i, curve in enumerate(self.curves):
                curve.setData(t, v[:, i])

            if self.follow_check.isChecked():
                w = self.window_spin.value()
                right = max(float(t[-1]), w)
                self.plot.setXRange(right - w, right, padding=0)

            # 通道读数 10Hz 更新就够了，太快反而看不清
            self._value_counter += 1
            if self._value_counter % 3 == 0:
                idx = len(t) - 1
                if self.cursor_on and self._cursor_x is not None:
                    idx = int(np.searchsorted(t, self._cursor_x))
                    idx = max(0, min(idx, len(t) - 1))
                    self.cursor_label.setText(f"光标 t = {t[idx]:.3f} s")
                self._update_values(v[idx])

        # 帧率/统计每 0.5 秒刷一次
        if now - self._last_stats_time >= 0.5:
            dt = now - self._last_stats_time
            rate = (stats["frames"] - self._last_frames) / dt if dt > 0 else 0.0
            self._last_frames = stats["frames"]
            self._last_stats_time = now
            self.stats_label.setText(
                f"帧 {stats['frames']}  |  {rate:.1f} Hz  |  "
                f"错位 {stats['resync']}  |  坏帧 {stats['bad_tail']}  |  "
                f"收 {fmt_bytes(stats['bytes'])}"
            )

    def _update_values(self, vals):
        for i, it in enumerate(self.items):
            it.setText(1, fmt_value(vals[i]))

    # ---------- 设置保存 ----------
    def _settings(self):
        return QtCore.QSettings("GongChuang", "SerialScope")

    def _load_settings(self):
        s = self._settings()
        self.refresh_ports()
        port = s.value("port", "", str)
        if port:
            idx = self.port_combo.findData(port)
            if idx < 0:
                # 上次用的设备现在不在列表里（没插），也先把名字留着
                self.port_combo.addItem(port, port)
                idx = self.port_combo.findData(port)
            if idx >= 0:
                self.port_combo.setCurrentIndex(idx)

        baud = s.value("baud", "115200", str)
        idx = self.baud_combo.findText(baud)
        if idx >= 0:
            self.baud_combo.setCurrentIndex(idx)
        else:
            self.baud_combo.setEditText(baud)

        self.demo_check.setChecked(s.value("demo", False, bool))
        self.reconnect_check.setChecked(s.value("reconnect", True, bool))
        self.follow_check.setChecked(s.value("follow", True, bool))
        self.window_spin.setValue(s.value("window", 10.0, float))

        auto_y = s.value("auto_y", True, bool)
        self.auto_y_check.setChecked(auto_y)
        self._on_auto_y(auto_y)

        vis = s.value("visible", "", str)
        if isinstance(vis, str) and len(vis) == N_CHANNELS:
            for i, ch in enumerate(vis):
                self.items[i].setCheckState(
                    0, Qt.CheckState.Checked if ch == "1" else Qt.CheckState.Unchecked
                )

        self._on_demo_toggled(self.demo_check.isChecked())

    def _save_settings(self):
        if not self._save_settings_enabled:
            return
        try:
            # 取勾选状态；窗口正在销毁时控件可能已经失效，取不到就别写
            vis = "".join(
                "1" if it.checkState(0) == Qt.CheckState.Checked else "0"
                for it in self.items
            )
        except Exception:
            return
        if len(vis) != N_CHANNELS:
            return

        s = self._settings()
        s.setValue("port", self.port_combo.currentData() or "")
        s.setValue("baud", self.baud_combo.currentText())
        s.setValue("demo", self.demo_check.isChecked())
        s.setValue("reconnect", self.reconnect_check.isChecked())
        s.setValue("follow", self.follow_check.isChecked())
        s.setValue("auto_y", self.auto_y_check.isChecked())
        s.setValue("window", self.window_spin.value())
        s.setValue("visible", vis)

    def closeEvent(self, event):
        self._save_settings()
        if self.worker is not None:
            self.worker.stop()
            self.worker.wait(2000)
        event.accept()


# ==================== 启动入口 ====================
def apply_dark_theme(app):
    """整个程序用暗色主题，和示波器背景配起来顺眼。"""
    app.setStyle("Fusion")
    pal = QtGui.QPalette()
    pal.setColor(QtGui.QPalette.ColorRole.Window, QtGui.QColor("#171c22"))
    pal.setColor(QtGui.QPalette.ColorRole.WindowText, QtGui.QColor("#dde3ea"))
    pal.setColor(QtGui.QPalette.ColorRole.Base, QtGui.QColor("#12171d"))
    pal.setColor(QtGui.QPalette.ColorRole.AlternateBase, QtGui.QColor("#1b222a"))
    pal.setColor(QtGui.QPalette.ColorRole.Text, QtGui.QColor("#dde3ea"))
    pal.setColor(QtGui.QPalette.ColorRole.Button, QtGui.QColor("#242c35"))
    pal.setColor(QtGui.QPalette.ColorRole.ButtonText, QtGui.QColor("#dde3ea"))
    pal.setColor(QtGui.QPalette.ColorRole.Highlight, QtGui.QColor("#2d7ff9"))
    pal.setColor(QtGui.QPalette.ColorRole.HighlightedText, QtGui.QColor("#ffffff"))
    pal.setColor(QtGui.QPalette.ColorRole.ToolTipBase, QtGui.QColor("#242c35"))
    pal.setColor(QtGui.QPalette.ColorRole.ToolTipText, QtGui.QColor("#dde3ea"))
    pal.setColor(QtGui.QPalette.ColorRole.PlaceholderText, QtGui.QColor("#8a97a6"))
    pal.setColor(
        QtGui.QPalette.ColorGroup.Disabled,
        QtGui.QPalette.ColorRole.Text,
        QtGui.QColor("#6f7b88"),
    )
    pal.setColor(
        QtGui.QPalette.ColorGroup.Disabled,
        QtGui.QPalette.ColorRole.ButtonText,
        QtGui.QColor("#6f7b88"),
    )
    app.setPalette(pal)


def run_selftest(app):
    """不用接硬件，自己跑两秒演示模式，检查解析和界面是否正常。"""
    ok = True

    # 1) 先单测解析器：故意塞垃圾和半帧
    p = FrameParser()
    vals = np.arange(N_CHANNELS, dtype="<f4")
    good = HEAD_BYTES + vals.tobytes() + TAIL_BYTES
    frames = p.feed(b"\x00\xff" + good + b"\x12" + good[:20])
    if len(frames) != 1 or not np.allclose(frames[0], np.arange(N_CHANNELS)):
        print("解析器测试失败：第一帧没解出来")
        ok = False
    frames = p.feed(good[20:])
    if len(frames) != 1:
        print("解析器测试失败：跨包半帧没拼回来")
        ok = False

    # 2) 再跑窗口 + 演示模式，看两秒能收多少帧
    win = MainWindow(start_demo=True, save_settings=False)
    win.demo_check.setChecked(True)
    win._connect()
    result = {"frames": 0}

    def finish():
        t, v, stats = win.store.snapshot()
        result["frames"] = stats["frames"]
        print(f"演示模式：收到 {stats['frames']} 帧，{len(t)} 个采样点")
        if win.worker is not None:
            win.worker.stop()
            win.worker.wait(2000)
        app.quit()

    QtCore.QTimer.singleShot(2200, finish)
    # 兜底：万一 finish 里出了异常，8 秒后也强制退出，别把安装脚本卡住
    QtCore.QTimer.singleShot(8000, app.quit)
    app.exec()

    if result["frames"] < 100:
        print("界面测试失败：两秒内帧数太少")
        ok = False
    return 0 if ok else 1


def parse_args(argv):
    ap = argparse.ArgumentParser(description="串口示波器")
    ap.add_argument("--demo", action="store_true", help="启动后直接用演示模式")
    ap.add_argument("--selftest", action="store_true", help="自检（不需要硬件）")
    ap.add_argument(
        "--screenshot", metavar="PNG", help="启动演示模式并把窗口截图存到指定文件"
    )
    ap.add_argument("--port", help="启动后直接连接这个串口，如 /dev/ttyUSB0")
    ap.add_argument("--baud", type=int, default=115200, help="波特率，默认 115200")
    return ap.parse_args(argv)


def apply_cli_port(win, args):
    """命令行给了 --port 就自动填上并连接，省得每次手点。"""
    if not args.port:
        return
    win.demo_check.setChecked(False)
    idx = win.port_combo.findData(args.port)
    if idx < 0:
        idx = win.port_combo.findText(args.port)
    if idx < 0:
        win.port_combo.addItem(args.port, args.port)
        idx = win.port_combo.findData(args.port)
    win.port_combo.setCurrentIndex(idx)
    win.baud_combo.setEditText(str(args.baud))
    QtCore.QTimer.singleShot(300, win._connect)


def main(argv=None):
    args = parse_args(argv if argv is not None else sys.argv[1:])

    app = QtWidgets.QApplication(sys.argv[:1])
    app.setApplicationName("serial-scope")
    app.setDesktopFileName("serial-scope")
    apply_dark_theme(app)

    if not HAS_PYQTGRAPH:
        # 自检（install.sh 里调用）时没有界面，打印就好，别弹模态框把脚本卡死
        if args.selftest:
            print(f"导入 pyqtgraph 失败：{PYQTGRAPH_ERROR}")
            print("请先运行 install.sh 下载依赖。")
            return 1
        QtWidgets.QMessageBox.critical(
            None,
            "缺少 pyqtgraph",
            "没装 pyqtgraph，画不了曲线。\n\n"
            "在终端里运行：\n"
            f"bash {HERE / 'install.sh'}\n\n"
            f"详细错误：{PYQTGRAPH_ERROR}",
        )
        return 1

    if args.selftest:
        return run_selftest(app)

    if args.screenshot:
        win = MainWindow(start_demo=not args.port, save_settings=False)
        win.resize(1280, 760)
        win.show()
        if args.port:
            apply_cli_port(win, args)
        else:
            QtCore.QTimer.singleShot(300, win._connect)

        def shot():
            win.grab().save(args.screenshot)
            win.worker.stop()
            win.worker.wait(2000)
            app.quit()

        QtCore.QTimer.singleShot(2500, shot)
        app.exec()
        return 0

    win = MainWindow(start_demo=args.demo)
    apply_cli_port(win, args)
    win.show()
    return app.exec()


if __name__ == "__main__":
    sys.exit(main())
