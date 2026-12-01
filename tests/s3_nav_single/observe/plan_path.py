#!/usr/bin/env python3
"""S3 观察探针：/plan 路径合理性。

旁路式：只订阅 /plan，并用 TF 读当前位姿，不发目标、不写系统。
判据：
  1) /plan 非空；
  2) 路径起点与当前机器人位姿的距离 ≤ S3_START_TOL（默认 0.5 m）；
  3) 若提供目标（stimulus/goal.json 或 --goal x,y），末端偏差 ≤ S3_GOAL_TOL（默认 0.75 m）；
  4) 端点在路径坐标系不是 map 时只记录，不做“到点偏差”判定。
阈值全部可用环境变量覆盖，先立骨架。
"""

import argparse
import json
import math
import os
import sys
import time

import rclpy
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

sys.path.insert(0, os.path.join(
    os.path.dirname(os.path.abspath(__file__)), '..', '..', 'lib'))
import probe  # noqa: E402
import record  # noqa: E402

STAGE = 's3_nav_single'
CHECK = 'plan_path'
EXPECTED = '路径非空、起点贴当前位姿、末端贴近目标（提供目标时）'
TIMEOUT = float(os.environ.get('S3_TIMEOUT', '120'))
START_TOL = float(os.environ.get('S3_START_TOL', '0.5'))
GOAL_TOL = float(os.environ.get('S3_GOAL_TOL', '0.75'))
GOAL_FILE = os.path.join(
    os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
    'stimulus', 'goal.json')
BASE_FRAMES = ('base_footprint', 'base_link')


class PlanProbe(Node):
    def __init__(self):
        super().__init__('s3_plan_path_probe')
        self.path = None
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        qos, _ = probe.qos_matching_publisher(self, '/plan')
        self.create_subscription(Path, '/plan', self._on_plan, qos)

    def _on_plan(self, msg):
        if getattr(msg, 'poses', None):
            self.path = msg

    def robot_pose(self, frame):
        for base in BASE_FRAMES:
            try:
                tf = self.buffer.lookup_transform(frame, base, Time())
                return tf.transform.translation
            except TransformException:
                continue
        return None


def load_goal(args):
    if args.goal:
        parts = [part for part in args.goal.replace(' ', ',').split(',') if part]
        if len(parts) == 2:
            return float(parts[0]), float(parts[1]), '命令行 --goal'
    if os.path.isfile(GOAL_FILE):
        try:
            with open(GOAL_FILE, encoding='utf-8') as handle:
                data = json.load(handle)
            return float(data['x']), float(data['y']), 'stimulus/goal.json'
        except Exception:
            return None
    return None


def run(args):
    node = PlanProbe()
    try:
        deadline = time.monotonic() + TIMEOUT
        while time.monotonic() < deadline and node.path is None:
            rclpy.spin_once(node, timeout_sec=0.2)
        path = node.path
        if path is None:
            return 'FAIL', ('%.0f 秒内未收到非空 /plan：目标未发出、规划失败，'
                            '或 planner 未发布计划' % TIMEOUT)

        frame = (getattr(path, 'header', None).frame_id or 'map')
        poses = list(path.poses)
        start = poses[0].pose.position
        end = poses[-1].pose.position

        pose = node.robot_pose(frame)
        details = ['路径 %d 个点，坐标系 %s' % (len(poses), frame)]
        if pose is None:
            details.append('当前位姿不可用（TF %s→base 查不到）' % frame)
            return 'FAIL', '；'.join(details)
        start_error = math.hypot(start.x - pose.x, start.y - pose.y)
        details.append('起点偏差 %.3f m（阈值 %.2f）' % (start_error, START_TOL))

        goal = load_goal(args)
        goal_error = None
        if goal and frame == 'map':
            goal_x, goal_y, source = goal
            goal_error = math.hypot(end.x - goal_x, end.y - goal_y)
            details.append('末端偏差 %.3f m（阈值 %.2f，目标来自 %s）'
                           % (goal_error, GOAL_TOL, source))
        elif goal:
            details.append('目标已知，但路径坐标系是 %s 而非 map，未判定到点偏差' % frame)
        else:
            details.append('未提供目标（无 stimulus/goal.json、无 --goal），'
                           '只记录末端 (%.2f, %.2f)' % (end.x, end.y))

        failed = start_error > START_TOL or (
            goal_error is not None and goal_error > GOAL_TOL)
        return ('FAIL' if failed else 'PASS'), '；'.join(details)
    finally:
        node.destroy_node()


def main():
    parser = argparse.ArgumentParser(description=EXPECTED)
    parser.add_argument('--session', default='')
    parser.add_argument('--goal', default='', help='目标 x,y（可选，优先于 goal.json）')
    args = parser.parse_args()
    rclpy.init()
    probe.abort_on_sigint()
    started = time.monotonic()
    try:
        verdict, actual = run(args)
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
