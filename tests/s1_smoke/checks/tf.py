#!/usr/bin/env python3
"""S1 tf：base_link→lidar_link、base_link→imu_link 两条变换可查。

帧名取自仓库实际 URDF（sensors/lidar.urdf.xacro、sensors/imu.urdf.xacro），
不是通用的 laser/imu 命名。
"""

import argparse
import os
import sys
import time

import rclpy
import tf2_ros
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'lib'))
import probe  # noqa: E402
import record  # noqa: E402

STAGE = 's1_smoke'
CHECK = 'tf'
EXPECTED = 'base_link→lidar_link、base_link→imu_link 两条 TF 可查'
TIMEOUT = 10.0
PAIRS = (('base_link', 'lidar_link'), ('base_link', 'imu_link'))


def collect(buffer):
    found = {}
    for parent, child in PAIRS:
        try:
            stamped = buffer.lookup_transform(
                parent, child, Time(), timeout=Duration(seconds=0.0))
            translation = stamped.transform.translation
            found[child] = 'x=%.3f y=%.3f z=%.3f' % (
                translation.x, translation.y, translation.z)
        except Exception:
            continue
    return found


def run():
    node = Node('s1_tf_probe')
    buffer = tf2_ros.Buffer(cache_time=Duration(seconds=10.0))
    listener = tf2_ros.TransformListener(buffer, node)
    try:
        ok, _ = probe.spin_until(
            node, lambda: (len(collect(buffer)) == len(PAIRS), collect(buffer)), TIMEOUT)
        found = collect(buffer)
        actual = '; '.join(
            '%s→%s: %s' % (parent, child, found.get(child, '缺失'))
            for parent, child in PAIRS)
        if not found:
            actual += '；' + probe.HINT
        return ('PASS' if ok else 'FAIL'), actual
    finally:
        del listener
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
