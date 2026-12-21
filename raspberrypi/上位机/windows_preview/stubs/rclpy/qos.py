"""rclpy.qos 的最小空壳：只为让 motion_gui 在 Windows 预览里能 import。"""


class ReliabilityPolicy:
    RELIABLE = 'reliable'
    BEST_EFFORT = 'best_effort'


class DurabilityPolicy:
    VOLATILE = 'volatile'
    TRANSIENT_LOCAL = 'transient_local'


class QoSProfile:
    def __init__(self, **kwargs):
        for key, value in kwargs.items():
            setattr(self, key, value)
