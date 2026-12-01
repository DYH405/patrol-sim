#!/usr/bin/env python3
"""S2 段3：等 AMCL 发布 map→odom 变换。

只查 TF，不依赖 daemon；失败时区分是“没发 TF”还是“AMCL 没拿到起点”。
"""

import argparse
import math
import os
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

sys.path.insert(0, os.path.join(
    os.path.dirname(os.path.abspath(__file__)), '..', '..', 'lib'))
import probe  # noqa: E402
import record  # noqa: E402

STAGE = 's2_localization'
CHECK = 'tf_map_odom'
EXPECTED = 'map→odom 变换可查（AMCL 已接管定位 TF）'
TIMEOUT = 20.0


class TfProbe(Node):
    def __init__(self):
        super().__init__('s2_tf_map_odom_probe')
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)


def yaw_of(quaternion):
    x, y, z, w = quaternion.x, quaternion.y, quaternion.z, quaternion.w
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def run():
    node = TfProbe()
    try:
        deadline = time.monotonic() + TIMEOUT
        last_error = 'none'
        while time.monotonic() < deadline:
            try:
                tf = node.buffer.lookup_transform('map', 'odom', Time())
                trans = tf.transform.translation
                yaw = yaw_of(tf.transform.rotation)
                amcl = [name for name in node.get_node_names() if 'amcl' in name]
                note = ('；图中 amcl 节点：%s' % ','.join(sorted(amcl)) if amcl
                        else '；本轮暂未列出 amcl 节点（节点发现未完成，以段4 为准）')
                return 'PASS', ('map→odom 可查：x=%.3f y=%.3f yaw=%.3f%s'
                                % (trans.x, trans.y, yaw, note))
            except TransformException as exc:
                last_error = exc.__class__.__name__
            rclpy.spin_once(node, timeout_sec=0.2)
        amcl = [name for name in node.get_node_names() if 'amcl' in name]
        return 'FAIL', ('20 秒内查不到 map→odom（最后错误 %s；图中 amcl 节点 %s）：'
                        'AMCL 未发布定位 TF；检查段1/2 的 initial pose 是否落地、'
                        '/scan 是否有数据、AMCL 粒子是否全灭'
                        '（nav2 日志搜 cannot publish a pose / particle）'
                        % (last_error, ','.join(sorted(amcl)) if amcl
                           else '本轮暂未列出（节点发现未完成，以段4 为准）'))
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
