#!/usr/bin/env python3
"""S1 model：/gazebo/model_states 中含机器人模型。"""

import argparse
import os
import sys
import time

import rclpy
from gazebo_msgs.msg import ModelStates
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'lib'))
import probe  # noqa: E402
import record  # noqa: E402

STAGE = 's1_smoke'
CHECK = 'model'
EXPECTED = '/gazebo/model_states 中含机器人模型 basic_diff_drive_robot'
TIMEOUT = 8.0
ROBOT = 'basic_diff_drive_robot'


class ModelProbe(Node):
    def __init__(self):
        super().__init__('s1_model_probe')
        self.names = []
        self.create_subscription(
            ModelStates, '/gazebo/model_states', self._on_states, qos_profile_sensor_data)

    def _on_states(self, msg):
        self.names = list(msg.name)

    def matches(self):
        hits = [name for name in self.names if name == ROBOT]
        hits += [name for name in self.names if name != ROBOT and 'robot' in name.lower()]
        return hits


def run():
    node = ModelProbe()
    try:
        ok, _ = probe.spin_until(
            node, lambda: (bool(node.matches()), node.names), TIMEOUT)
        if not node.names:
            return 'FAIL', '8 秒内未收到 /gazebo/model_states；' + probe.HINT
        actual = '模型 %d 个: %s；匹配 %s' % (
            len(node.names), ','.join(node.names) or '(空)',
            ','.join(node.matches()) or '(无)')
        return ('PASS' if ok else 'FAIL'), actual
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
