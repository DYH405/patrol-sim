#!/usr/bin/env python3
"""S3 观察探针：/navigate_to_pose 的 action 反馈。

旁路式：只订阅。记录 number_of_recoveries / distance_remaining 等字段；
recovery 只记录，超过阈值（默认 3）才升 FAIL。阈值可用
S3_RECOVERY_FAIL 覆盖，观察窗口用 S3_TIMEOUT 覆盖。
"""

import argparse
import os
import sys
import time

import rclpy
from nav2_msgs.action import NavigateToPose
from rclpy.node import Node

sys.path.insert(0, os.path.join(
    os.path.dirname(os.path.abspath(__file__)), '..', '..', 'lib'))
import probe  # noqa: E402
import record  # noqa: E402

STAGE = 's3_nav_single'
CHECK = 'feedback'
EXPECTED = '收到 action 反馈，且 number_of_recoveries 不超过阈值'
TIMEOUT = float(os.environ.get('S3_TIMEOUT', '120'))
RECOVERY_FAIL = int(os.environ.get('S3_RECOVERY_FAIL', '3'))
IDLE_STOP = 3.0


class FeedbackProbe(Node):
    def __init__(self):
        super().__init__('s3_feedback_probe')
        qos, _ = probe.qos_matching_publisher(
            self, '/navigate_to_pose/_action/feedback')
        self.count = 0
        self.recoveries = 0
        self.min_distance = None
        self.last_distance = None
        self.last_pose = None
        self.last_recv = 0.0
        self.create_subscription(
            NavigateToPose.Feedback, '/navigate_to_pose/_action/feedback',
            self._on_feedback, qos)

    def _on_feedback(self, msg):
        self.count += 1
        self.last_recv = time.monotonic()
        self.recoveries = max(self.recoveries,
                              int(getattr(msg, 'number_of_recoveries', 0) or 0))
        distance = getattr(msg, 'distance_remaining', None)
        if distance is not None:
            value = float(distance)
            self.last_distance = value
            self.min_distance = value if self.min_distance is None else min(
                self.min_distance, value)
        pose = getattr(msg, 'current_pose', None)
        if pose is not None:
            self.last_pose = pose


def run():
    node = FeedbackProbe()
    try:
        deadline = time.monotonic() + TIMEOUT
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
            if node.count and time.monotonic() - node.last_recv > IDLE_STOP:
                break
        if not node.count:
            return 'FAIL', ('%.0f 秒内未收到 /navigate_to_pose/_action/feedback：'
                            '目标未发出或未进入执行；确认 stimulus/nav_single.py 已运行'
                            % TIMEOUT)
        actual = ('反馈 %d 条；number_of_recoveries 最大 %d（阈值 %d）；'
                  'distance_remaining 最近 %s、最小 %s'
                  % (node.count, node.recoveries, RECOVERY_FAIL,
                     ('%.2f m' % node.last_distance) if node.last_distance is not None else '无',
                     ('%.2f m' % node.min_distance) if node.min_distance is not None else '无'))
        if node.recoveries > RECOVERY_FAIL:
            return 'FAIL', actual + '：recovery 次数超过阈值'
        return 'PASS', actual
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
