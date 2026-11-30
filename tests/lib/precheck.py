#!/usr/bin/env python3
"""系统预检：/clock 与 /odom 都收不到帧时返回 3（SKIP）。

只做订阅计数，不看 daemon 缓存；判活逻辑与各探针一致。
"""

import os
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import probe  # noqa: E402

WINDOW = 5.0


class Precheck(Node):
    def __init__(self):
        super().__init__('s1_precheck')
        self.clock_frames = 0
        self.odom_frames = 0
        self.create_subscription(
            Clock, '/clock', self._on_clock, qos_profile_sensor_data)
        self.create_subscription(
            Odometry, '/odom', self._on_odom, qos_profile_sensor_data)

    def _on_clock(self, _msg):
        self.clock_frames += 1

    def _on_odom(self, _msg):
        self.odom_frames += 1


def main():
    rclpy.init()
    probe.abort_on_sigint()
    node = Precheck()
    try:
        deadline = time.monotonic() + WINDOW
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        print('[INTERRUPTED] precheck | Ctrl-C', flush=True)
        return 130
    finally:
        node.destroy_node()
        rclpy.shutdown()
    if node.clock_frames == 0 and node.odom_frames == 0:
        print(probe.HINT)
        return 3
    print('/clock 帧=%d，/odom 帧=%d（%.1f 秒预检）' % (
        node.clock_frames, node.odom_frames, WINDOW))
    return 0


if __name__ == '__main__':
    sys.exit(main())
