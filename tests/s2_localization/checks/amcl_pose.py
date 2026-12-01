#!/usr/bin/env python3
"""S2 段4：/amcl_pose 持续更新。

AMCL 只在位移/转角超过 update_min_d / update_min_a 时才更新位姿并发布
/amcl_pose；车停着不动时本来就不出消息。因此本段在收不到消息时，会原地
小幅转动（±0.5 rad 再回正）主动触发一次更新，再等位姿，而不是降低条数要求。

失败时区分：话题不存在 / 话题存在但没数据 / 有数据但 QoS 不匹配，并把
amcl 的 update_min_d、update_min_a、set_initial_pose 当前值写进 actual。
"""

import argparse
import os
import sys
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

sys.path.insert(0, os.path.join(
    os.path.dirname(os.path.abspath(__file__)), '..', '..', 'lib'))
import probe  # noqa: E402
import record  # noqa: E402

STAGE = 's2_localization'
CHECK = 'amcl_pose'
EXPECTED = '/amcl_pose 在窗口内持续更新（至少 3 条且时间戳递增；停车时原地小幅转动触发）'
MIN_MSGS = 3
GRAPH_WAIT = 5.0
HISTORY_WAIT = 1.0
DRIVE_SEC = 2.5
DRIVE_ANGULAR = 0.2
AFTER_WAIT = 10.0


class AmclProbe(Node):
    def __init__(self):
        super().__init__('s2_amcl_pose_probe')
        self.samples = []
        self.scan_frames = 0
        self.publisher_note = ''
        self.qos_note = ''
        self.subscribed = False
        self._sub = None
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(
            LaserScan, '/scan', self._on_scan, qos_profile_sensor_data)

    def _on_scan(self, _msg):
        self.scan_frames += 1

    def _on_pose(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.samples.append((stamp, msg.header.frame_id,
                             msg.pose.pose.position.x, msg.pose.pose.position.y))

    def try_subscribe(self):
        """发布端出现后再订阅，并按发布端 QoS 匹配，避免把 QoS 不匹配误报成没数据。"""
        infos = probe.publishers(self, '/amcl_pose')
        if not infos:
            return False
        reliability, durability = probe.qos_summary(infos[0])
        names = [info.node_name for info in infos if info.node_name]
        self.publisher_note = '发布者 %d%s，QoS %s/%s' % (
            len(infos), ('（%s）' % ','.join(sorted(set(names)))) if names else '',
            reliability, durability)
        qos, note = probe.qos_matching_publisher(self, '/amcl_pose')
        self.qos_note = note
        self._sub = self.create_subscription(
            PoseWithCovarianceStamped, '/amcl_pose', self._on_pose, qos)
        self.subscribed = True
        return True

    def enough(self):
        return (len(self.samples) >= MIN_MSGS
                and self.samples[-1][0] > self.samples[0][0])

    def drive(self, seconds, angular_z):
        msg = Twist()
        msg.angular.z = angular_z
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            self.cmd_pub.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.05)
        self.cmd_pub.publish(Twist())

    def stop(self):
        for _ in range(5):
            self.cmd_pub.publish(Twist())
            time.sleep(0.02)


def params_note(node):
    try:
        amcl = probe.find_node(node, 'amcl')
    except Exception as exc:
        return '；参数读取失败：%s' % exc.__class__.__name__
    if not amcl:
        return '；参数读取失败：图中找不到 amcl 节点'
    values, error = probe.remote_parameters(
        node, amcl, ('update_min_d', 'update_min_a', 'set_initial_pose'))
    if error:
        return '；参数读取失败：%s' % error
    if not values:
        return '；参数读取失败：服务返回空'
    return '；amcl 参数 ' + ' '.join('%s=%s' % item for item in sorted(values.items()))


def scan_state(node):
    pubs = probe.publishers(node, '/scan')
    if not pubs:
        return '话题不存在（无发布者）', 0
    if node.scan_frames == 0:
        return '有发布者但窗口内 0 帧', len(pubs)
    return '%d 帧' % node.scan_frames, len(pubs)


def run():
    node = AmclProbe()
    try:
        # 1) 等发布端出现（AMCL 可能比本探针晚起来）
        deadline = time.monotonic() + GRAPH_WAIT
        while time.monotonic() < deadline and not node.subscribed:
            node.try_subscribe()
            rclpy.spin_once(node, timeout_sec=0.2)

        # 2) 先收 1 秒：若已在更新（车在动），就不需要主动驱动
        deadline = time.monotonic() + HISTORY_WAIT
        while time.monotonic() < deadline and not node.enough():
            rclpy.spin_once(node, timeout_sec=0.2)

        drove = False
        if node.subscribed and not node.enough():
            # 3) 原地转 +0.5 rad 再转回，越过 update_min_a（0.2 rad）触发更新
            drove = True
            node.drive(DRIVE_SEC, DRIVE_ANGULAR)
            node.drive(DRIVE_SEC, -DRIVE_ANGULAR)
            node.stop()
            deadline = time.monotonic() + AFTER_WAIT
            while time.monotonic() < deadline and not node.enough():
                rclpy.spin_once(node, timeout_sec=0.2)

        motion_note = ('收不到消息时原地转了 ±%.1f rad 以越过 update_min_a 阈值'
                       % (DRIVE_SEC * DRIVE_ANGULAR)) if drove else '等待期间已在更新'
        note = params_note(node)

        if node.enough():
            samples = node.samples
            actual = ('/amcl_pose %d 条，stamp %.1f→%.1f，frame=%s，最新 x=%.2f y=%.2f；%s%s'
                      % (len(samples), samples[0][0], samples[-1][0],
                         samples[-1][1] or '?', samples[-1][2], samples[-1][3],
                         motion_note, note))
            if node.qos_note:
                actual += '；' + node.qos_note
            return 'PASS', actual

        amcl_nodes = [name for name in node.get_node_names() if 'amcl' in name]

        # 情况一：/amcl_pose 根本不存在（没有发布者）
        if not node.subscribed:
            scan_text, _ = scan_state(node)
            actual = ('/amcl_pose 话题不存在（%.0f 秒内无发布者）：图中 amcl 节点 %s；'
                      '/scan %s%s。未起 Nav2/AMCL 或 AMCL 未激活'
                      % (GRAPH_WAIT,
                         '有（%s）' % ','.join(sorted(amcl_nodes)) if amcl_nodes else '无',
                         scan_text, note))
            return 'FAIL', actual

        # 情况二：话题存在但没有数据
        scan_text, scan_pubs = scan_state(node)
        prefix = '/amcl_pose 有发布者但 0 条（%s；已等待并尝试主动触发）：' % (
            node.publisher_note)
        if node.qos_note:
            prefix += node.qos_note + '；'
        if scan_pubs == 0:
            detail = ('/scan 话题不存在（无发布者）：雷达/桥接没起来，AMCL 没有输入；'
                      '确认 Gazebo 激光插件与 /scan 重映射')
        elif node.scan_frames == 0:
            detail = ('/scan 有发布者但 0 帧：检查 /scan 的 QoS（雷达多为 best_effort）'
                      '以及是否被重映射到别的话题')
        else:
            detail = ('/scan 正常（%s）：AMCL 收到了激光且机器人已转动，仍不发位姿；'
                      '查 amcl 的 scan_topic、日志里的 cannot publish a pose / particle'
                      % scan_text)
        return 'FAIL', prefix + detail + note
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
