#!/usr/bin/env python3
"""S3 观察探针：/navigate_to_pose 的 action 状态。

旁路式：只订阅，不发目标、不写系统。目标由 stimulus/ 下用户自己的脚本发出。
判据：观察到目标被接受（ACCEPTED/EXECUTING/SUCCEEDED 等非 UNKNOWN 状态）。
"""

import argparse
import os
import sys
import time

import rclpy
from action_msgs.msg import GoalStatusArray
from rclpy.node import Node

sys.path.insert(0, os.path.join(
    os.path.dirname(os.path.abspath(__file__)), '..', '..', 'lib'))
import probe  # noqa: E402
import record  # noqa: E402

STAGE = 's3_nav_single'
CHECK = 'action_status'
EXPECTED = '观察到 NavigateToPose 目标被接受（非 UNKNOWN 状态）'
TIMEOUT = float(os.environ.get('S3_TIMEOUT', '120'))  # 可调：观察窗口（秒）
STATUS_NAMES = {
    0: 'UNKNOWN', 1: 'ACCEPTED', 2: 'EXECUTING', 3: 'CANCELING',
    4: 'SUCCEEDED', 5: 'ABORTED', 6: 'CANCELED',
}
TERMINAL = {4, 5, 6}


class StatusProbe(Node):
    def __init__(self):
        super().__init__('s3_action_status_probe')
        qos, _ = probe.qos_matching_publisher(
            self, '/navigate_to_pose/_action/status')
        self.history = []
        self.final = None
        self.create_subscription(
            GoalStatusArray, '/navigate_to_pose/_action/status', self._on_status, qos)

    def _on_status(self, msg):
        statuses = getattr(msg, 'status_list', None) or []
        for item in statuses:
            code = getattr(item, 'status', 0)
            if code and (not self.history or self.history[-1] != code):
                self.history.append(code)
            if code in TERMINAL:
                self.final = code


def run():
    node = StatusProbe()
    try:
        deadline = time.monotonic() + TIMEOUT
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
            if node.final is not None:
                break
        if node.final is not None:
            trail = '→'.join(STATUS_NAMES.get(code, str(code)) for code in node.history)
            return 'PASS', '目标被接受，最终状态 %s（观察到 %s）' % (
                STATUS_NAMES.get(node.final, node.final), trail or '无')
        if node.history:
            trail = '→'.join(STATUS_NAMES.get(code, str(code)) for code in node.history)
            return 'PASS', '目标被接受，观察窗口内未结束（观察到 %s）' % trail
        return 'FAIL', ('%.0f 秒内未观察到任何 NavigateToPose 目标：'
                        'stimulus/nav_single.py 是否已启动并发出了目标' % TIMEOUT)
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
