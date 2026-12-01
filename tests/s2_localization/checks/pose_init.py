#!/usr/bin/env python3
"""S2 段1：向 /initialpose 发一条 map 系初始位姿。

只判“消息是否成功发出”，订阅者是否存在由段2 单独判，
这样失败时能一眼看出卡在“发”还是“收”。
"""

import argparse
import math
import os
import sys
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

sys.path.insert(0, os.path.join(
    os.path.dirname(os.path.abspath(__file__)), '..', '..', 'lib'))
import probe  # noqa: E402
import record  # noqa: E402

STAGE = 's2_localization'
CHECK = 'pose_init'
EXPECTED = '/initialpose 上发出 map 系初始位姿（默认与 patrol_config.initial_point 一致）'
WAIT_SUB = 10.0


class InitPosePublisher(Node):
    def __init__(self):
        super().__init__('s2_pose_init_probe')
        qos = QoSProfile(depth=10,
                         reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.VOLATILE)
        self.pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', qos)

    def publish_pose(self, x, y, yaw):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        msg.pose.pose.position.z = 0.0
        msg.pose.pose.orientation.x = 0.0
        msg.pose.pose.orientation.y = 0.0
        msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
        # 协方差取 Nav2 示例同量级：x/y 0.25 m²，yaw 0.0685 rad²
        cov = [0.0] * 36
        cov[0] = 0.25
        cov[7] = 0.25
        cov[35] = 0.0685
        msg.pose.covariance = cov
        self.pub.publish(msg)


def run(x, y, yaw):
    node = InitPosePublisher()
    try:
        probe.spin_until(
            node,
            lambda: (node.count_subscribers('/initialpose') > 0, None),
            WAIT_SUB)
        subs = node.count_subscribers('/initialpose')
        node.publish_pose(x, y, yaw)
        probe.spin_for(node, 0.5)
        if subs > 0:
            actual = '已发布 map 系初始位姿 x=%.2f y=%.2f yaw=%.2f（订阅者 %d）' % (
                x, y, yaw, subs)
        else:
            actual = '已发布 map 系初始位姿 x=%.2f y=%.2f yaw=%.2f（订阅者 0，消息暂无落点，见段2）' % (
                x, y, yaw)
        return 'PASS', actual
    finally:
        node.destroy_node()


def main():
    parser = argparse.ArgumentParser(description=EXPECTED)
    parser.add_argument('--session', default='')
    parser.add_argument('--x', type=float, default=0.0)
    parser.add_argument('--y', type=float, default=0.0)
    parser.add_argument('--yaw', type=float, default=0.0)
    args = parser.parse_args()
    rclpy.init()
    probe.abort_on_sigint()
    started = time.monotonic()
    try:
        verdict, actual = run(args.x, args.y, args.yaw)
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
