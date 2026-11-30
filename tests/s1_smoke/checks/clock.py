#!/usr/bin/env python3
"""S1 clock：/clock 在 3 秒内持续推进。"""

import argparse
import os
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'lib'))
import probe  # noqa: E402
import record  # noqa: E402

STAGE = 's1_smoke'
CHECK = 'clock'
EXPECTED = '/clock 在 3 秒内持续推进（rclpy 订阅计数，不走 daemon）'
FIRST_TIMEOUT = 5.0
WINDOW = 3.0


class ClockProbe(Node):
    def __init__(self):
        super().__init__('s1_clock_probe')
        self.samples = []
        self.create_subscription(Clock, '/clock', self._on_clock, qos_profile_sensor_data)

    def _on_clock(self, msg):
        self.samples.append((time.monotonic(), msg.clock.sec + msg.clock.nanosec * 1e-9))


def run():
    node = ClockProbe()
    try:
        ok, _ = probe.spin_until(
            node, lambda: (len(node.samples) > 0, len(node.samples)), FIRST_TIMEOUT)
        if not ok:
            return 'FAIL', '5 秒内未收到 /clock（use_sim_time 未开或仿真没起）；' + probe.HINT
        start_count = len(node.samples)
        start_sim = node.samples[-1][1]
        probe.spin_for(node, WINDOW)
        frames = len(node.samples) - start_count
        delta = node.samples[-1][1] - start_sim
        actual = '/clock 3 秒新增 %d 帧，sim 时间推进 %.3f s' % (frames, delta)
        return ('PASS' if frames >= 2 and delta > 0 else 'FAIL'), actual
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
    except Exception as exc:  # 探针自身异常也记为 FAIL，不吞掉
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
