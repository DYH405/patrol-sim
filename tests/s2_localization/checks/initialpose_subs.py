#!/usr/bin/env python3
"""S2 段2：/initialpose 上是否存在订阅者（AMCL）。

只看 ROS 图里的订阅关系，不发消息、不依赖 daemon 缓存。
"""

import argparse
import os
import sys
import time

import rclpy
from rclpy.node import Node

sys.path.insert(0, os.path.join(
    os.path.dirname(os.path.abspath(__file__)), '..', '..', 'lib'))
import probe  # noqa: E402
import record  # noqa: E402

STAGE = 's2_localization'
CHECK = 'initialpose_subs'
EXPECTED = '/initialpose 至少 1 个订阅者（AMCL 的初始位姿入口）'
TIMEOUT = 10.0


class SubsProbe(Node):
    def __init__(self):
        super().__init__('s2_initialpose_subs_probe')

    def subscriber_names(self):
        try:
            infos = self.get_subscriptions_info_by_topic('/initialpose')
            names = [info.node_name or '节点名未广播' for info in infos]
            return ['节点名未广播' if name == '_NODE_NAME_UNKNOWN_' else name
                    for name in names]
        except (AttributeError, NotImplementedError):
            return ['?'] * self.count_subscribers('/initialpose')


def run():
    node = SubsProbe()
    try:
        probe.spin_until(
            node,
            lambda: (len(node.subscriber_names()) > 0, None),
            TIMEOUT)
        names = node.subscriber_names()
        amcl = [name for name in node.get_node_names() if 'amcl' in name]
        if amcl:
            amcl_note = '图中 amcl 节点：%s' % ','.join(sorted(amcl))
        else:
            amcl_note = ('图中暂未列出 amcl 节点（节点名未广播，无法确认该订阅者归属；'
                         '以段3/段4 的 amcl 判定为准）')
        if names:
            actual = '/initialpose 订阅者 %d：%s；%s' % (
                len(names), ', '.join(sorted(set(names))), amcl_note)
            return 'PASS', actual
        return 'FAIL', ('10 秒内 /initialpose 无订阅者（%s）：确认 nav2_bringup 的 amcl 已启动、'
                        '话题没有被重映射、QoS 为 reliable（AMCL 订阅端用默认 reliable）'
                        % amcl_note)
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
