#!/usr/bin/env python3
"""S1 topics：/scan、/odom、/imu 都有帧且计数有增量。"""

import argparse
import os
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'lib'))
import probe  # noqa: E402
import record  # noqa: E402

STAGE = 's1_smoke'
CHECK = 'topics'
EXPECTED = '/scan、/odom、/imu 均收到帧，且 3 秒窗口内计数有增量'
FIRST_TIMEOUT = 10.0
WINDOW = 3.0

SPECS = (
    ('scan', LaserScan, '/scan'),
    ('odom', Odometry, '/odom'),
    ('imu', Imu, '/imu'),
)


class TopicsProbe(Node):
    def __init__(self):
        super().__init__('s1_topics_probe')
        self.counts = {name: 0 for name, _, _ in SPECS}
        for name, msg_type, topic in SPECS:
            self.create_subscription(
                msg_type, topic, self._counter(name), qos_profile_sensor_data)

    def _counter(self, name):
        def _cb(_msg):
            self.counts[name] += 1
        return _cb

    def all_seen(self):
        return all(count > 0 for count in self.counts.values())

    def summary(self):
        return ', '.join('%s=%d' % (name, self.counts[name]) for name, _, _ in SPECS)


def run():
    node = TopicsProbe()
    try:
        ok, _ = probe.spin_until(node, lambda: (node.all_seen(), node.counts), FIRST_TIMEOUT)
        if not ok:
            missing = [name for name, _, _ in SPECS if node.counts[name] == 0]
            if all(count == 0 for count in node.counts.values()):
                return 'FAIL', '10 秒内 /scan、/odom、/imu 均无帧；' + probe.HINT
            return 'FAIL', '10 秒内缺帧: %s（当前 %s）' % (','.join(missing), node.summary())
        base = dict(node.counts)
        probe.spin_for(node, WINDOW)
        deltas = {name: node.counts[name] - base[name] for name, _, _ in SPECS}
        actual = '3 秒增量 ' + ', '.join('%s=+%d' % (name, deltas[name]) for name, _, _ in SPECS)
        ok = all(delta > 0 for delta in deltas.values())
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
