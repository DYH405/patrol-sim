#!/usr/bin/env python3
"""S2 段5（可选）：AMCL 位姿与 Gazebo 真值的水平误差，作 ATE 的即时近似。

与段4 同源问题：AMCL 停车不更新，且 /amcl_pose 是 transient_local 发布，
晚加入的 volatile 订阅拿不到留档。这里按发布端 QoS 订阅，并在没有新鲜位姿时
原地小幅转动触发更新，再与 /gazebo/model_states 按时间戳配对；阈值不变。
"""

import argparse
import math
import os
import sys
import time

import rclpy
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock

sys.path.insert(0, os.path.join(
    os.path.dirname(os.path.abspath(__file__)), '..', '..', 'lib'))
import probe  # noqa: E402
import record  # noqa: E402

STAGE = 's2_localization'
CHECK = 'ate'
EXPECTED = 'AMCL 位姿与真值的水平误差：均值 ≤ 0.5 m 且最大 ≤ 1.5 m（无真值时 SKIP）'
SAMPLES = 10
ROBOT = 'basic_diff_drive_robot'
MAX_MEAN = 0.5
MAX_ERR = 1.5
FRESH_SEC = 1.5
GRAPH_WAIT = 5.0
DRIVE_SEC = 2.5
DRIVE_ANGULAR = 0.2
AFTER_WAIT = 10.0


class AteProbe(Node):
    def __init__(self):
        super().__init__('s2_ate_probe')
        self.amcl = None          # (stamp, x, y)
        self.amcl_recv = 0.0      # 收到位姿的单调时刻，/clock 不可用时作兜底
        self.sim_now = 0.0        # /clock 最新时间，作真值的时间基准
        self.fresh_mode = 'arrival'
        self.errors = []
        self.truth_seen = 0
        self.subscribed = False
        self.publisher_note = ''
        self.qos_note = ''
        self._sub = None
        self._last_sample = 0.0
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        # ModelStates 没有 header，真值时间取 /clock；/clock 缺失时退回收包时刻
        self.create_subscription(Clock, '/clock', self._on_clock, 10)
        self.create_subscription(
            ModelStates, '/gazebo/model_states', self._on_models,
            qos_profile_sensor_data)

    def _on_clock(self, msg):
        self.sim_now = msg.clock.sec + msg.clock.nanosec * 1e-9

    def _on_amcl(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.amcl = (stamp, msg.pose.pose.position.x, msg.pose.pose.position.y)
        self.amcl_recv = time.monotonic()

    def _fresh(self):
        """位姿是否足够新：优先 /clock 与位姿 stamp 对齐，否则看收包时刻。"""
        if self.amcl is None:
            return False
        if self.sim_now > 0 and self.amcl[0] > 0:
            self.fresh_mode = 'stamp'
            return abs(self.sim_now - self.amcl[0]) <= FRESH_SEC
        self.fresh_mode = 'arrival'
        return time.monotonic() - self.amcl_recv <= FRESH_SEC

    def _on_models(self, msg):
        self.truth_seen += 1
        if not self._fresh():
            return
        now = time.monotonic()
        if now - self._last_sample < 0.2:
            return
        names = getattr(msg, 'name', None)
        poses = getattr(msg, 'pose', None)
        if not names or not poses:
            return
        try:
            index = list(names).index(ROBOT)
        except ValueError:
            return
        if index >= len(poses):
            return
        truth = poses[index].position
        self.errors.append(math.hypot(truth.x - self.amcl[1],
                                      truth.y - self.amcl[2]))
        self._last_sample = now

    def try_subscribe(self):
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
            PoseWithCovarianceStamped, '/amcl_pose', self._on_amcl, qos)
        self.subscribed = True
        return True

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


def run():
    node = AteProbe()
    try:
        deadline = time.monotonic() + GRAPH_WAIT
        while time.monotonic() < deadline and not node.subscribed:
            node.try_subscribe()
            rclpy.spin_once(node, timeout_sec=0.2)

        deadline = time.monotonic() + 0.5
        while time.monotonic() < deadline and len(node.errors) < SAMPLES:
            rclpy.spin_once(node, timeout_sec=0.1)

        drove = False
        if node.subscribed and len(node.errors) < SAMPLES:
            # 原地转 +0.5 rad 再转回：位置不变，但越过 update_min_a 触发新位姿
            drove = True
            node.drive(DRIVE_SEC, DRIVE_ANGULAR)
            node.drive(DRIVE_SEC, -DRIVE_ANGULAR)
            node.stop()
            deadline = time.monotonic() + AFTER_WAIT
            while time.monotonic() < deadline and len(node.errors) < SAMPLES:
                rclpy.spin_once(node, timeout_sec=0.2)

        if node.truth_seen == 0:
            return 'SKIP', ('未收到 /gazebo/model_states 真值，ATE 跳过；'
                            '似然分数 AMCL 无公开话题，本段只算位置误差')

        motion_note = ('收不到新位姿时原地转了 ±%.1f rad 以越过 update_min_a 阈值'
                       % (DRIVE_SEC * DRIVE_ANGULAR)) if drove else '等待期间已有新位姿'

        if not node.errors:
            if not node.subscribed:
                return 'FAIL', ('/amcl_pose 话题不存在（%.0f 秒内无发布者）：'
                                'AMCL 未启动或未激活' % GRAPH_WAIT)
            detail = ('/amcl_pose 有发布者但未收到可配对的数据（%s；已%s）：'
                      '先过段4；检查 AMCL 是否激活、位姿时间戳与真值是否对齐'
                      % (node.publisher_note, motion_note))
            if node.qos_note:
                detail += '；' + node.qos_note
            return 'FAIL', detail

        errors = node.errors
        mean = sum(errors) / len(errors)
        worst = max(errors)
        fresh_note = ('时间戳差 ≤%.1f s（基准 /clock）' % FRESH_SEC
                      if node.fresh_mode == 'stamp'
                      else '按收包时刻对齐 ≤%.1f s（/clock 缺失）' % FRESH_SEC)
        actual = ('ATE 近似：%d 对样本（位姿与真值%s），'
                  '水平误差 均值 %.3f m、最大 %.3f m'
                  '（阈值 均值≤%.1f、最大≤%.1f；似然分数无公开话题；%s）'
                  % (len(errors), fresh_note, mean, worst,
                     MAX_MEAN, MAX_ERR, motion_note))
        if node.qos_note:
            actual += '；' + node.qos_note
        return ('PASS' if mean <= MAX_MEAN and worst <= MAX_ERR else 'FAIL'), actual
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
