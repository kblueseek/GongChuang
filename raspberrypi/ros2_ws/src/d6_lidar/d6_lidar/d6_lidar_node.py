#!/usr/bin/env python3
"""D6 激光雷达 Pi 端节点：USB 串口 -> 整圈 sensor_msgs/LaserScan。

为什么在 Pi 上：雷达装在车上、USB 插在 Pi，串口只能有一个读者。
上位机通过 /d6/scan_raw 订阅，angle_cw/mount_rel 的换算仍在上位机做。
"""
from __future__ import annotations

import math
import threading

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from .protocol import D6Lidar


class D6LidarNode(Node):
    def __init__(self):
        super().__init__('d6_lidar')
        self.declare_parameter('port', '/dev/ttyUSB0')
        self.declare_parameter('baud', 230400)
        self.declare_parameter('topic', '/d6/scan_raw')
        self.declare_parameter('frame_id', 'd6_laser_dev')
        self.declare_parameter('bins', 400)
        self.declare_parameter('range_min_m', 0.12)
        self.declare_parameter('range_max_m', 8.0)
        self.declare_parameter('scan_time_s', 0.1)

        self._port = str(self.get_parameter('port').value)
        self._baud = int(self.get_parameter('baud').value)
        topic = str(self.get_parameter('topic').value)
        self._frame_id = str(self.get_parameter('frame_id').value)
        self._bins = max(16, int(self.get_parameter('bins').value))
        self._rmin = float(self.get_parameter('range_min_m').value)
        self._rmax = float(self.get_parameter('range_max_m').value)
        self._scan_time = float(self.get_parameter('scan_time_s').value)

        self._lock = threading.Lock()
        self._ranges = [math.inf] * self._bins
        self._inten = [0.0] * self._bins
        self._acc_has = False
        self._lidar = None

        # 上位机用 SensorDataQoS（best effort）订阅，避免 WiFi 下 reliable 积压
        self._pub = self.create_publisher(LaserScan, topic, qos_profile_sensor_data)
        self._try_open()
        self.create_timer(2.0, self._try_open)
        self.get_logger().info(f'D6 节点就绪：{self._port} @ {self._baud} -> {topic}')

    def _try_open(self):
        if self._lidar is not None:
            return
        dev = D6Lidar(self._port, self._baud, on_frame=self._on_frame,
                      on_log=self.get_logger().info)
        if dev.open():
            self._lidar = dev
            self.get_logger().info(f'D6 已打开：{self._port} @ {self._baud}')
        else:
            self.get_logger().warning(f'D6 打不开：{dev.error}（2 秒后重试）')

    # 串口线程回调：按起始包(ring)切整圈，装满 bins 后发布
    def _on_frame(self, pts, ring):
        with self._lock:
            if ring and self._acc_has:
                self._publish_locked()
                self._ranges = [math.inf] * self._bins
                self._inten = [0.0] * self._bins
                self._acc_has = False
            for ang, dist_mm, inten in pts:
                if dist_mm < self._rmin * 1000.0 or dist_mm > self._rmax * 1000.0:
                    continue
                idx = int(round((ang % 360.0) / 360.0 * self._bins)) % self._bins
                self._ranges[idx] = dist_mm / 1000.0
                self._inten[idx] = float(inten)
                self._acc_has = True

    def _publish_locked(self):
        msg = LaserScan()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self._frame_id
        msg.angle_min = 0.0
        msg.angle_increment = 2.0 * math.pi / self._bins
        msg.angle_max = msg.angle_min + (self._bins - 1) * msg.angle_increment
        msg.scan_time = self._scan_time
        msg.time_increment = self._scan_time / self._bins
        msg.range_min = self._rmin
        msg.range_max = self._rmax
        msg.ranges = [float(v) for v in self._ranges]
        msg.intensities = [float(v) for v in self._inten]
        self._pub.publish(msg)

    def destroy_node(self):
        if self._lidar is not None:
            try:
                self._lidar.close()
            except Exception:  # noqa: BLE001
                pass
            self._lidar = None
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = D6LidarNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
