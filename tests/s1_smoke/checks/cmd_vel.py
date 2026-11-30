#!/usr/bin/env python3
"""S1 cmd_vel：发一个小速度指令，/odom 位姿应随之变化。

注意：会真的驱动仿真里的机器人（前进 0.15 m/s × 2 s，约 0.3 m），
只在独立冒烟时用；跑正式实验前请确认没有别的节点在发 /cmd_vel。
"""

import argparse
import math
import os
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'lib'))
import probe  # noqa: E402
import record  # noqa: E402

STAGE = 's1_smoke'
CHECK = 'cmd_vel'
EXPECTED = '发 /cmd_vel(linear.x=0.15) 2 秒后，/odom 位移 > 0.02 m 或航向变化 > 0.02 rad'
ODOM_TIMEOUT = 5.0
RUN_SECONDS = 2.0
SPEED = 0.15
MIN_MOVE = 0.02


class CmdProbe(Node):
    def __init__(self):
        super().__init__('s1_cmd_vel_probe')
        self.latest = None
        self.create_subscription(Odometry, '/odom', self._on_odom, 10)
        self.publisher = self.create_publisher(Twist, '/cmd_vel', 10)

    def _on_odom(self, msg):
        self.latest = msg

    def pose(self):
        position = self.latest.pose.pose.position
        quaternion = self.latest.pose.pose.orientation
        yaw = math.atan2(2.0 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y),
                         1.0 - 2.0 * (quaternion.y * quaternion.y + quaternion.z * quaternion.z))
        return position.x, position.y, yaw

    def publish_speed(self, linear_x):
        twist = Twist()
        twist.linear.x = linear_x
        self.publisher.publish(twist)


def run():
    node = CmdProbe()
    try:
        ok, _ = probe.spin_until(node, lambda: (node.latest is not None, None), ODOM_TIMEOUT)
        if not ok:
            return 'FAIL', '5 秒内未收到 /odom，无法判断是否运动；' + probe.HINT
        start_x, start_y, start_yaw = node.pose()
        deadline = time.monotonic() + RUN_SECONDS
        while time.monotonic() < deadline:
            node.publish_speed(SPEED)
            rclpy.spin_once(node, timeout_sec=0.05)
        node.publish_speed(0.0)
        probe.spin_for(node, 0.5)
        end_x, end_y, end_yaw = node.pose()
        distance = math.hypot(end_x - start_x, end_y - start_y)
        dyaw = abs(math.atan2(math.sin(end_yaw - start_yaw), math.cos(end_yaw - start_yaw)))
        actual = '位移 %.3f m，航向变化 %.3f rad（%.1f s, %.2f m/s）' % (
            distance, dyaw, RUN_SECONDS, SPEED)
        return ('PASS' if distance > MIN_MOVE or dyaw > MIN_MOVE else 'FAIL'), actual
    finally:
        node.destroy_node()


def main():
    parser = argparse.ArgumentParser(description=EXPECTED)
    parser.add_argument('--session', default='')
    args = parser.parse_args()
    rclpy.init()
    probe.abort_on_sigint()
    started = time.monotonic()
    try:
        verdict, actual = run()
    except KeyboardInterrupt:
        print('[INTERRUPTED] %s | Ctrl-C' % CHECK, flush=True)
        return 130
    except Exception as exc:
        verdict, actual = 'FAIL', '探针异常: %r' % (exc,)
    elapsed = time.monotonic() - started
    rclpy.shutdown()
    entry = record.make_entry(STAGE, CHECK, EXPECTED, actual, elapsed, verdict,
                              CHECK + '.log' if args.session else '')
    print('[%s] %s | %s | %.2fs' % (verdict, CHECK, actual, elapsed), flush=True)
    if args.session:
        record.write_check(args.session, entry)
    return record.exit_code(verdict)


if __name__ == '__main__':
    sys.exit(main())
