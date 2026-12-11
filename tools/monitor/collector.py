#!/usr/bin/env python3
"""运行监控采集端（schema v2）。

常驻进程每 1 Hz 采一帧。两种运行方式：
- `--once`：采一帧、终端打一屏、原子写一份 JSON 后退出；
- `--serve [PORT]`：采集循环在后台线程按 1 Hz 刷新，HTTP 在主线程提供
  `/latest.json`、`/healthz`、`/`（只读调试页），Ctrl-C 干净退出；
  `--static-dir DIR` 可把别人的页面挂到 `/static/` 下同源访问。

设计约束：
- 判活只用 rclpy 订阅计数，不调用 `ros2 topic hz/echo/list`，不经过 daemon 缓存；
- TF 用 tf2 Buffer 探测；导航状态读 action status 与 lifecycle 服务，服务不可用时降级 gray；
- 每个叶子项都带 status 与 reason；status 只有四个值：
  green（正常）/ yellow（可疑）/ red（异常）/ gray（未启动或采集不到）；
- 阈值判定只在采集端做；JSON 写入走「同目录 tmp + fsync + os.replace」；
- 顶层 seq 自增、generated_at 同时给 ISO 与 epoch 秒，前端据此判断数据是否中断；
- 没有 ROS 的环境（如未装 rclpy 的 Windows）也输出一帧全 gray 并正常退出，不用假数据。

用法：
    python3 tools/monitor/collector.py --once
    python3 tools/monitor/collector.py --once --window 3 --out /tmp/frame.json
    python3 tools/monitor/collector.py --serve 8000
    python3 tools/monitor/collector.py --serve 8000 --static-dir ./web
    python3 tools/monitor/collector.py --serve 8000 --replay examples/sample_normal.json
"""

import argparse
import json
import math
import mimetypes
import os
import signal
import socket
import sys
import threading
import time
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import unquote, urlsplit

SCHEMA_VERSION = 2
STEP_S = 1.0
SERIES_MAX_POINTS = 60
GREEN, YELLOW, RED, GRAY = 'green', 'yellow', 'red', 'gray'
GOAL_UNKNOWN = 'unknown'  # action 目标的“无状态”名字，与红绿灯灰度无关
DEFAULT_OUT = os.path.join(
    os.path.dirname(os.path.abspath(__file__)), 'out', 'latest.json')
STATUS_ORDER = {GREEN: 0, GRAY: 1, YELLOW: 2, RED: 3}
STATUS_NAMES = {
    0: GOAL_UNKNOWN, 1: 'accepted', 2: 'executing', 3: 'canceling',
    4: 'succeeded', 5: 'aborted', 6: 'canceled',
}
LIFECYCLE_NAMES = {
    1: 'unconfigured', 2: 'inactive', 3: 'active', 4: 'finalized',
    5: 'configuring', 6: 'cleaningup', 7: 'shuttingdown', 8: 'errorprocessing',
}

# 每个话题：名称、消息类型、期望 Hz、0 帧策略、订阅 QoS。
# 期望 0 表示事件式话题（只记录频率，不做 Hz 高低判定）。
TOPICS = [
    ('/clock', 'Clock', 0.0, RED, 'sensor'),
    ('/odom', 'Odometry', 50.0, RED, 'sensor'),
    ('/scan', 'LaserScan', 10.0, RED, 'sensor'),
    ('/imu', 'Imu', 50.0, RED, 'sensor'),
    ('/tf', 'TFMessage', 0.0, RED, 'sensor'),
    ('/tf_static', 'TFMessage', 0.0, GRAY, 'transient'),
    ('/amcl_pose', 'PoseWithCovarianceStamped', 0.2, YELLOW, 'sensor'),
    ('/plan', 'Path', 0.2, GRAY, 'sensor'),
]

# 按启动顺序排列：Gazebo → Nav2 → RViz → 巡检脚本。
PROCESSES = [
    {'name': 'gzserver', 'patterns': ['gzserver'], 'optional': False},
    {'name': 'nav2', 'patterns': ['nav2_container', 'bringup_launch.py'], 'optional': False},
    {'name': 'rviz2', 'patterns': ['rviz2'], 'optional': True},
    {'name': 'patrol_node', 'patterns': ['patrol_node', 'patrol_mission'], 'optional': False},
]

TF_PAIRS = [
    ('map->odom', '/amcl_pose'),
    ('odom->base_footprint', '/odom'),
    ('base_link->lidar_link', '/scan'),
    ('base_link->imu_link', '/imu'),
    ('base_link->camera_link', None),
]

# 事件式话题：窗口内有帧就算正常，不按 Hz 高低判定。
EVENT_TOPICS = {'/amcl_pose', '/plan'}

# 静态变换：固定安装，robot_state_publisher 只在启动时经 /tf_static 发一次，
# 时间戳恒为 0，不能按“多久没更新”判。优先用时间戳识别，取不到时才回退此白名单。
STATIC_TF_PAIRS = {
    'base_link->lidar_link',
    'base_link->imu_link',
    'base_link->camera_link',
}

LIFECYCLE_NODES = ['controller_server', 'planner_server', 'bt_navigator', 'amcl']
ACTION_STATUS_TOPIC = '/navigate_to_pose/_action/status'


def generated_at():
    epoch = time.time()
    return {
        'iso': datetime.fromtimestamp(epoch).astimezone().isoformat(timespec='seconds'),
        'epoch': round(epoch, 3),
    }


def next_seq(path):
    """读上一次写出的 JSON 取 seq + 1；读不到就从 1 开始。"""
    try:
        with open(path, encoding='utf-8') as handle:
            return int(json.load(handle).get('seq', 0)) + 1
    except Exception:
        return 1


def load_ros_types():
    """返回 (types, None) 或 (None, 原因)。任何缺失都降级成 unknown 路径。"""
    try:
        import rclpy
        from action_msgs.msg import GoalStatusArray
        from geometry_msgs.msg import PoseWithCovarianceStamped
        from lifecycle_msgs.srv import GetState
        from nav_msgs.msg import Odometry, Path
        from rclpy.node import Node
        from rclpy.parameter import Parameter
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from rclpy.time import Time
        from rosgraph_msgs.msg import Clock
        from sensor_msgs.msg import Imu, LaserScan
        from tf2_msgs.msg import TFMessage
        from tf2_ros import Buffer, TransformListener
        return {
            'rclpy': rclpy, 'Node': Node, 'QoSProfile': QoSProfile,
            'DurabilityPolicy': DurabilityPolicy,
            'Parameter': Parameter,
            'ReliabilityPolicy': ReliabilityPolicy, 'Time': Time,
            'Clock': Clock, 'Odometry': Odometry, 'Path': Path,
            'LaserScan': LaserScan, 'Imu': Imu, 'TFMessage': TFMessage,
            'PoseWithCovarianceStamped': PoseWithCovarianceStamped,
            'GoalStatusArray': GoalStatusArray, 'GetState': GetState,
            'Buffer': Buffer, 'TransformListener': TransformListener,
        }, None
    except Exception as exc:  # 未 source / 未安装 ROS 都会走到这里
        return None, 'ROS2 Python 环境不可用：%s: %s' % (type(exc).__name__, exc)


def read_proc_cmdlines():
    """Linux /proc 扫描：pid、cmdline、RSS。非 Linux 返回 None。"""
    if not os.path.isdir('/proc'):
        return None
    page = 4096
    try:
        page = os.sysconf('SC_PAGE_SIZE')
    except (AttributeError, ValueError, OSError):
        pass
    entries = []
    for name in os.listdir('/proc'):
        if not name.isdigit():
            continue
        try:
            with open('/proc/%s/cmdline' % name, 'rb') as handle:
                raw = handle.read()
            with open('/proc/%s/statm' % name) as handle:
                statm = handle.read().split()
        except OSError:
            continue
        cmd = ' '.join(part.decode('utf-8', 'replace')
                       for part in raw.split(b'\x00') if part)
        if not cmd:
            continue
        rss_kb = int(statm[1]) * page // 1024 if len(statm) > 1 else None
        entries.append({'pid': int(name), 'cmd': cmd, 'rss_kb': rss_kb})
    return entries


def build_processes():
    entries = read_proc_cmdlines()
    result = {}
    if entries is None:
        for spec in PROCESSES:
            result[spec['name']] = {
                'status': GRAY,
                'reason': '非 Linux 环境（无 /proc），无法检测进程',
                'optional': spec['optional'], 'pids': [], 'rss_mb': None,
            }
        return result

    for spec in PROCESSES:
        hits = [item for item in entries
                if any(pattern in item['cmd'] for pattern in spec['patterns'])]
        if hits:
            rss = [item['rss_kb'] for item in hits if item['rss_kb'] is not None]
            result[spec['name']] = {
                'status': GREEN,
                'reason': '运行中：pid=%s' % ','.join(str(item['pid']) for item in hits),
                'optional': spec['optional'],
                'pids': [item['pid'] for item in hits],
                'rss_mb': round(sum(rss) / 1024.0, 1) if rss else None,
            }
        else:
            result[spec['name']] = {
                'status': YELLOW if spec['optional'] else RED,
                'reason': '未检测到进程（可选组件）' if spec['optional'] else '未检测到进程',
                'optional': spec['optional'], 'pids': [], 'rss_mb': None,
            }
    return result


def read_cpu_times():
    try:
        with open('/proc/stat') as handle:
            parts = handle.readline().split()
    except OSError:
        return None
    if not parts or parts[0] != 'cpu':
        return None
    try:
        values = [int(item) for item in parts[1:9]]
    except ValueError:
        return None
    idle = values[3] + (values[4] if len(values) > 4 else 0)
    return sum(values), idle


def read_meminfo():
    try:
        with open('/proc/meminfo') as handle:
            lines = handle.readlines()
    except OSError:
        return None
    values = {}
    for line in lines:
        key, _, rest = line.partition(':')
        if key in ('MemTotal', 'MemAvailable'):
            values[key] = int(rest.strip().split()[0])
    if 'MemTotal' not in values or 'MemAvailable' not in values:
        return None
    return values['MemTotal'], values['MemAvailable']


def system_snapshot():
    cpu = read_cpu_times()
    mem = read_meminfo()
    if cpu is None and mem is None:
        return None
    return {'cpu': cpu, 'mem': mem}


def build_system(previous, current):
    if current is None:
        return {
            'status': GRAY,
            'reason': '无 /proc（非 Linux 环境），无法读取 CPU/内存',
            'cpu_percent': None, 'mem_percent': None, 'load1': None,
            'mem_total_mb': None, 'mem_used_mb': None, 'rtf': None,
        }
    cpu_percent = None
    if previous and previous['cpu'] and current['cpu']:
        total_delta = current['cpu'][0] - previous['cpu'][0]
        idle_delta = current['cpu'][1] - previous['cpu'][1]
        if total_delta > 0:
            cpu_percent = round(100.0 * (1.0 - idle_delta / float(total_delta)), 1)
    mem_percent = used_mb = total_mb = None
    if current['mem']:
        total_mb = round(current['mem'][0] / 1024.0, 1)
        used_mb = round((current['mem'][0] - current['mem'][1]) / 1024.0, 1)
        if current['mem'][0] > 0:
            mem_percent = round(100.0 * (current['mem'][0] - current['mem'][1])
                                / current['mem'][0], 1)
    try:
        load1 = round(os.getloadavg()[0], 2)
    except (AttributeError, OSError):
        load1 = None

    if cpu_percent is None and mem_percent is None:
        status, reason = GRAY, 'CPU/内存读数不可用'
    elif (cpu_percent is not None and cpu_percent >= 90.0) or \
            (mem_percent is not None and mem_percent >= 90.0):
        status = YELLOW
        reason = 'CPU %.1f%%，内存 %.1f%%（接近上限）' % (cpu_percent or 0.0, mem_percent or 0.0)
    else:
        status = GREEN
        reason = 'CPU %s%%，内存 %s%%' % (
            '%.1f' % cpu_percent if cpu_percent is not None else 'n/a',
            '%.1f' % mem_percent if mem_percent is not None else 'n/a')
    return {
        'status': status, 'reason': reason,
        'cpu_percent': cpu_percent, 'mem_percent': mem_percent, 'load1': load1,
        'mem_total_mb': total_mb, 'mem_used_mb': used_mb, 'rtf': None,
    }


def unknown_item(reason):
    return {'status': GRAY, 'reason': reason}


class RosSampler:
    """只订阅的采样器：计数、TF 缓存、action 状态、lifecycle 查询。"""

    def __init__(self, types):
        self.types = types
        types['rclpy'].init(args=[])
        self.node = types['Node']('monitor_collector')
        # 仿真时间：TF 与 /clock 都是 sim stamp，必须让 tf2 用同一时钟，否则缓存会被当成过期
        try:
            self.node.set_parameters([
                types['Parameter']('use_sim_time',
                                   types['Parameter'].Type.BOOL, True)])
        except Exception:
            pass
        self.qos = types['QoSProfile'](
            depth=50, reliability=types['ReliabilityPolicy'].BEST_EFFORT)
        # 静态 TF 只在启动时发一次，晚加入要用 transient_local 才能拿到留档
        self.transient_qos = types['QoSProfile'](
            depth=10,
            reliability=types['ReliabilityPolicy'].RELIABLE,
            durability=types['DurabilityPolicy'].TRANSIENT_LOCAL)
        qos_map = {'sensor': self.qos, 'transient': self.transient_qos}
        self.frames = {name: 0 for name, *_rest in TOPICS}
        self.series = {name: [] for name, *_rest in TOPICS}
        self.last_mono = {}
        self.sim_ns = 0
        self.clock_stamps = []
        self.rtf = None

        for name, type_name, _expected, _policy, qos_kind in TOPICS:
            self.node.create_subscription(
                types[type_name], name, self._make_callback(name),
                qos_map[qos_kind])

        self.buffer = types['Buffer']()
        self.listener = types['TransformListener'](self.buffer, self.node)
        self.goal_codes = None
        self.goal_received_mono = None
        self.node.create_subscription(
            types['GoalStatusArray'], ACTION_STATUS_TOPIC,
            self._on_goal_status, self.qos)

    def _make_callback(self, name):
        def callback(msg):
            self.frames[name] += 1
            self.last_mono[name] = time.monotonic()
            if name == '/clock' and hasattr(msg, 'clock'):
                self.sim_ns = int(msg.clock.sec) * 1000000000 + int(msg.clock.nanosec)
                self.clock_stamps.append(self.sim_ns)
                if len(self.clock_stamps) > 2000:
                    del self.clock_stamps[:-2000]
        return callback

    def _on_goal_status(self, msg):
        self.goal_codes = [getattr(item, 'status', 0)
                           for item in (getattr(msg, 'status_list', None) or [])]
        self.goal_received_mono = time.monotonic()

    def reset_window(self):
        for name in self.frames:
            self.frames[name] = 0
        self.clock_stamps = []
        self.rtf = None

    def sample(self, window_s):
        start = time.monotonic()
        next_step = start + STEP_S
        previous = {name: 0 for name in self.frames}
        while True:
            now = time.monotonic()
            if now - start >= window_s:
                break
            self.types['rclpy'].spin_once(self.node, timeout_sec=0.05)
            now = time.monotonic()
            if now >= next_step:
                for name in self.frames:
                    self.series[name].append(self.frames[name] - previous[name])
                    if len(self.series[name]) > SERIES_MAX_POINTS:
                        del self.series[name][:-SERIES_MAX_POINTS]
                    previous[name] = self.frames[name]
                next_step += STEP_S
        if len(self.clock_stamps) >= 2 and window_s > 0:
            sim_delta = self.clock_stamps[-1] - self.clock_stamps[0]
            self.rtf = round((sim_delta / 1e9) / window_s, 3)

    def count_publishers(self, name):
        try:
            return self.node.count_publishers(name)
        except Exception:
            return 0

    def build_topics(self, window_s):
        rtf = self.rtf
        result = {}
        for name, _type_name, expected, zero_policy, _qos_kind in TOPICS:
            frames = self.frames[name]
            publishers = self.count_publishers(name)
            hz = round(frames / window_s, 2) if window_s > 0 else None
            item = {
                'status': GRAY, 'reason': '',
                'hz': hz, 'expected_hz': expected, 'frames': frames,
                'publishers': publishers, 'zero_policy': zero_policy,
            }
            if name == '/clock':
                # /clock 的期望是“在走”，不比 50 Hz
                if frames > 0 and rtf is not None and rtf > 0:
                    item['status'] = GREEN
                    item['reason'] = '仿真时钟在走：窗口内 %d 帧，实时因子 %.2f' % (frames, rtf)
                elif frames > 0:
                    item['status'] = RED
                    item['reason'] = '时钟有消息但仿真时间未推进（rtf=0）'
                else:
                    item['status'] = RED if publishers else GRAY
                    item['reason'] = '窗口内 0 帧：/clock 未推进'
                result[name] = item
                continue

            is_event = expected <= 0 or zero_policy == GRAY or name in EVENT_TOPICS
            if is_event:
                if frames > 0:
                    item['status'] = GREEN
                    item['reason'] = '窗口内 %d 帧（事件式，只判有无）' % frames
                elif publishers > 0:
                    item['status'] = zero_policy
                    item['reason'] = ('有 %d 个发布者但窗口内 0 帧：'
                                      '事件式话题，可能未触发' % publishers)
                else:
                    item['reason'] = '窗口内 0 帧，且无发布者（系统未启动？）'
                result[name] = item
                continue

            effective = expected * rtf if (rtf and rtf > 0) else expected
            item['expected_hz_effective'] = round(effective, 2)
            if frames == 0:
                if publishers == 0:
                    item['reason'] = '窗口内 0 帧，且无发布者（系统未启动？）'
                else:
                    item['status'] = zero_policy
                    item['reason'] = ('窗口内 0 帧，但有 %d 个发布者：'
                                      '该话题可能未启动' % publishers)
            elif effective > 0 and hz < effective * 0.7:
                item['status'] = YELLOW
                item['reason'] = ('实测 %.2f Hz，低于折算期望 %.2f Hz（%.2f×rtf %.2f）的 70%%'
                                  % (hz, effective, expected, rtf or 1.0))
            elif effective > 0 and hz > effective * 1.5:
                item['status'] = YELLOW
                item['reason'] = ('实测 %.2f Hz，高于折算期望 %.2f Hz（%.2f×rtf %.2f）的 150%%'
                                  % (hz, effective, expected, rtf or 1.0))
            else:
                item['status'] = GREEN
                item['reason'] = ('实测 %.2f Hz（期望 %.2f×rtf %.2f=%.2f Hz）'
                                  % (hz or 0.0, expected, rtf if rtf is not None else 1.0,
                                     effective))
            result[name] = item
        return result

    def build_tf(self):
        types = self.types
        result = {}
        for pair, required_topic in TF_PAIRS:
            parent, child = pair.split('->')
            required = bool(required_topic) and self.frames.get(required_topic, 0) > 0
            try:
                transform = self.buffer.lookup_transform(parent, child, types['Time']())
            except Exception as exc:
                result[pair] = {
                    'status': RED if required else GRAY,
                    'reason': '查不到该变换（%s）' % type(exc).__name__,
                    'age_s': None, 'x': None, 'y': None, 'yaw': None,
                }
                continue
            translation = transform.transform.translation
            rotation = transform.transform.rotation
            yaw = math.atan2(2.0 * (rotation.w * rotation.z + rotation.x * rotation.y),
                             1.0 - 2.0 * (rotation.y * rotation.y + rotation.z * rotation.z))
            stamp = transform.header.stamp
            try:
                stamp_ns = int(stamp.sec) * 1000000000 + int(stamp.nanosec)
            except (AttributeError, TypeError, ValueError):
                stamp_ns = None
            # 静态变换在 tf2 里时间戳恒为 0；拿不到时间戳时才回退白名单
            is_static = (pair in STATIC_TF_PAIRS) if stamp_ns is None else (stamp_ns == 0)
            if is_static:
                result[pair] = {
                    'status': GREEN, 'reason': '静态变换（固定安装）',
                    'age_s': None,
                    'x': round(translation.x, 3), 'y': round(translation.y, 3),
                    'yaw': round(yaw, 3),
                }
                continue
            age = None
            if self.sim_ns and stamp_ns is not None:
                age = round((self.sim_ns - stamp_ns) / 1e9, 2)
                if age < 0:
                    age = None
            status, reason = GREEN, '变换可查'
            if age is not None and age > 2.0:
                status, reason = YELLOW, '变换存在，但已 %.2f 秒未更新' % age
            result[pair] = {
                'status': status, 'reason': reason, 'age_s': age,
                'x': round(translation.x, 3), 'y': round(translation.y, 3),
                'yaw': round(yaw, 3),
            }
        return result

    def _lifecycle_one(self, node_name):
        types = self.types
        service = '/%s/get_state' % node_name
        client = self.node.create_client(types['GetState'], service)
        try:
            if not client.service_is_ready() and not client.wait_for_service(timeout_sec=0.1):
                return unknown_item('服务 %s 未就绪（节点未启动或未激活）' % service)
            future = client.call_async(types['GetState'].Request())
            types['rclpy'].spin_until_future_complete(
                self.node, future, timeout_sec=0.3)
            if not future.done() or future.result() is None:
                return unknown_item('调用 %s 超时（0.3 s）' % service)
            state = future.result().current_state
            state_id = int(getattr(state, 'id', 0))
            label = getattr(state, 'label', '') or LIFECYCLE_NAMES.get(state_id, str(state_id))
            if state_id == 3:
                status = GREEN
            elif state_id in (4, 8):
                status = RED
            else:
                status = YELLOW
            return {
                'status': status, 'reason': 'lifecycle=%s(%d)' % (label, state_id),
                'state': label, 'state_id': state_id,
            }
        except Exception as exc:
            return unknown_item('lifecycle 查询异常：%s: %s' % (type(exc).__name__, exc))
        finally:
            self.node.destroy_client(client)

    def build_nav(self):
        publishers = self.count_publishers(ACTION_STATUS_TOPIC)
        if publishers > 0:
            action_server = {
                'status': GREEN, 'reason': 'action 服务在线（发布者 %d）' % publishers,
                'publishers': publishers,
            }
        else:
            action_server = {
                'status': GRAY, 'reason': '无 %s 发布者（Nav2 未启动？）' % ACTION_STATUS_TOPIC,
                'publishers': 0,
            }

        if self.goal_codes is None:
            goal_status = {
                'status': GRAY, 'reason': '窗口内未收到 action 状态（无目标或服务未起）',
                'last_status': None, 'last_status_name': None, 'age_s': None,
            }
        else:
            last = self.goal_codes[-1] if self.goal_codes else 0
            age = round(time.monotonic() - (self.goal_received_mono or 0.0), 2)
            if last in (1, 2, 4):
                status = GREEN
            elif last in (3, 5, 6):
                status = YELLOW
            else:
                status = GRAY
            goal_status = {
                'status': status,
                'reason': '最近目标状态 %s(%d)' % (STATUS_NAMES.get(last, '?'), last),
                'last_status': last,
                'last_status_name': STATUS_NAMES.get(last, GOAL_UNKNOWN),
                'age_s': age,
            }

        lifecycle = {name: self._lifecycle_one(name) for name in LIFECYCLE_NODES}
        return {'action_server': action_server, 'goal_status': goal_status,
                'lifecycle': lifecycle}

    def shutdown(self):
        try:
            self.node.destroy_node()
            self.types['rclpy'].shutdown()
        except Exception:
            pass


def unknown_frame(reason, seq):
    stamp = generated_at()
    frame = {
        'schema': SCHEMA_VERSION,
        'seq': seq,
        'host': socket.gethostname(),
        'generated_at': stamp,
        'mode': 'once',
        'window_s': 0.0,
        'rtf': None,
        'ros_available': False,
        'overall': unknown_item(reason),
        'processes': {},
        'topics': {},
        'tf': {},
        'nav': {
            'action_server': unknown_item(reason),
            'goal_status': unknown_item(reason),
            'lifecycle': {name: unknown_item(reason) for name in LIFECYCLE_NODES},
        },
        'system': unknown_item(reason),
        'series': {'window_s': 0.0, 'step_s': STEP_S, 'topics': {},
                   'note': '未采样'},
        'events': [{'t': stamp['iso'], 'text': reason}],
    }
    for spec in PROCESSES:
        frame['processes'][spec['name']] = {
            'status': GRAY, 'reason': reason,
            'optional': spec['optional'], 'pids': [], 'rss_mb': None,
        }
    for name, _type_name, expected, _policy, _qos_kind in TOPICS:
        frame['topics'][name] = {
            'status': GRAY, 'reason': reason,
            'hz': None, 'expected_hz': expected, 'frames': None,
            'publishers': None, 'zero_policy': None,
        }
    for pair, _topic in TF_PAIRS:
        frame['tf'][pair] = {
            'status': GRAY, 'reason': reason,
            'age_s': None, 'x': None, 'y': None, 'yaw': None,
        }
    return frame


def collect_leaves(frame):
    leaves = []
    for name, item in frame['processes'].items():
        leaves.append(('processes.' + name, item))
    for name, item in frame['topics'].items():
        leaves.append(('topics.' + name, item))
    for name, item in frame['tf'].items():
        leaves.append(('tf.' + name, item))
    leaves.append(('nav.action_server', frame['nav']['action_server']))
    leaves.append(('nav.goal_status', frame['nav']['goal_status']))
    for name, item in frame['nav']['lifecycle'].items():
        leaves.append(('nav.lifecycle.' + name, item))
    leaves.append(('system', frame['system']))
    return leaves


def diagnose_stage(frame):
    """按启动顺序指出第一个卡点：gazebo → clock → nav2 → bt_navigator → 话题 → 巡检脚本。"""
    processes = frame['processes']
    topics = frame['topics']

    if processes['gzserver']['status'] == RED:
        return '卡在 gazebo：gzserver 未启动'
    clock = topics.get('/clock') or {}
    if (clock.get('frames') or 0) == 0:
        if processes['gzserver']['status'] == GREEN:
            return '卡在 clock：gzserver 在跑但 /clock 未推进'
        return '卡在 clock：/clock 无数据'
    if processes['nav2']['status'] == RED:
        return '卡在 nav2：Nav2 未启动'
    bt_state = frame['nav']['lifecycle'].get('bt_navigator') or {}
    if bt_state.get('status') != GREEN:
        return '卡在 bt_navigator：未 active（%s）' % bt_state.get('reason', GRAY)
    for name in ('/scan', '/imu', '/odom', '/tf'):
        item = topics.get(name) or {}
        if item.get('status') == RED:
            return '卡在话题 %s：%s' % (name, item.get('reason', ''))
    for name in ('/scan', '/imu', '/odom', '/tf'):
        item = topics.get(name) or {}
        if item.get('status') == YELLOW:
            return '话题 %s 频率偏低：%s' % (name, item.get('reason', ''))
    if processes['patrol_node']['status'] == RED:
        return '巡检脚本未启动：patrol_node 进程缺失'
    if processes['rviz2']['status'] == YELLOW:
        return '链路正常，仅 rviz2 未开（可选）'
    return '链路正常'


def finalize(frame):
    leaves = collect_leaves(frame)
    counts = {GREEN: 0, YELLOW: 0, RED: 0, GRAY: 0}
    for _path, item in leaves:
        status = item.get('status', GRAY)
        counts[status] = counts.get(status, 0) + 1

    if not frame['ros_available']:
        frame['overall'] = {
            'status': GRAY,
            'reason': 'ROS 不可用，无法采样：%s' % frame['events'][0],
        }
        return frame

    worst = GREEN
    if counts[RED] > 0:
        worst = RED
    elif counts[YELLOW] > 0:
        worst = YELLOW
    elif counts[GREEN] == 0:
        worst = GRAY
    bad_names = [path for path, item in leaves
                 if item.get('status') == RED][:3]
    reason = '%s；green %d / yellow %d / red %d / gray %d' % (
        diagnose_stage(frame),
        counts[GREEN], counts[YELLOW], counts[RED], counts[GRAY])
    if bad_names:
        reason += '；异常：' + '、'.join(bad_names)
    frame['overall'] = {'status': worst, 'reason': reason}

    events = []
    stamp = frame['generated_at']['iso']
    for path, item in leaves:
        if item.get('status') in (RED, YELLOW):
            events.append({'t': stamp, 'text': '%s: %s' % (
                path, item.get('reason', ''))})
    rtf = frame.get('rtf')
    if isinstance(rtf, (int, float)) and rtf < 0.5:
        events.append({'t': stamp, 'text':
                       'rtf: 实时因子 %.2f，仿真跑不动（各话题期望已按 rtf 折算）' % rtf})
    frame['events'] = events[:20]
    return frame


def print_frame(frame, path):
    print('schema=%d seq=%d mode=%s window=%.1fs ros=%s generated_at=%s epoch=%.3f' % (
        frame['schema'], frame['seq'], frame['mode'], frame['window_s'],
        'yes' if frame['ros_available'] else 'no',
        frame['generated_at']['iso'], frame['generated_at']['epoch']))
    print('overall: %-7s %s' % (frame['overall']['status'], frame['overall']['reason']))
    if frame.get('rtf') is not None:
        print('rtf: %.2f（仿真时间 / 墙钟时间）' % frame['rtf'])

    print('processes:')
    for name, item in frame['processes'].items():
        extra = ''
        if item.get('pids'):
            extra = ' pids=%s' % ','.join(str(pid) for pid in item['pids'])
        if item.get('rss_mb') is not None:
            extra += ' rss=%.1fMB' % item['rss_mb']
        print('  %-14s %-7s %s%s' % (name, item['status'], item['reason'], extra))

    print('topics:')
    for name, item in frame['topics'].items():
        hz = 'n/a' if item.get('hz') is None else '%.2f' % item['hz']
        print('  %-14s %-7s hz=%-6s 期望=%-5.1f pubs=%-4s %s' % (
            name, item['status'], hz, item['expected_hz'],
            item.get('publishers'), item['reason']))

    print('tf:')
    for name, item in frame['tf'].items():
        age = 'n/a' if item.get('age_s') is None else '%.2fs' % item['age_s']
        print('  %-22s %-7s age=%-7s %s' % (name, item['status'], age, item['reason']))

    print('nav:')
    for name, item in frame['nav']['lifecycle'].items():
        print('  lifecycle.%-16s %-7s %s' % (name, item['status'], item['reason']))
    print('  action_server%s %s' % (' ' * 12, frame['nav']['action_server']['status']))
    print('  goal_status  %s' % frame['nav']['goal_status']['reason'])

    system = frame['system']
    print('system: %-7s cpu=%s mem=%s load1=%s' % (
        system['status'], system.get('cpu_percent'), system.get('mem_percent'),
        system.get('load1')))
    print('write: %s' % path)


def write_atomic(path, frame):
    directory = os.path.dirname(os.path.abspath(path))
    os.makedirs(directory, exist_ok=True)
    tmp_path = path + '.tmp'
    with open(tmp_path, 'w', encoding='utf-8') as handle:
        json.dump(frame, handle, ensure_ascii=False, indent=2)
        handle.write('\n')
        handle.flush()
        os.fsync(handle.fileno())
    os.replace(tmp_path, path)


def collect_ros_frame(types, seq, window_s, sampler, mode):
    previous = system_snapshot()
    sampler.reset_window()
    sampler.sample(window_s)
    system = build_system(previous, system_snapshot())
    system['rtf'] = sampler.rtf
    return {
        'schema': SCHEMA_VERSION,
        'seq': seq,
        'host': socket.gethostname(),
        'generated_at': generated_at(),
        'mode': mode,
        'window_s': window_s,
        'rtf': sampler.rtf,
        'ros_available': True,
        'overall': {'status': GRAY, 'reason': '未汇总'},
        'processes': build_processes(),
        'topics': sampler.build_topics(window_s),
        'tf': sampler.build_tf(),
        'nav': sampler.build_nav(),
        'system': system,
        'series': {'window_s': window_s, 'step_s': STEP_S,
                   'topics': sampler.series},
        'events': [],
    }


class CollectorState:
    """采集线程写、HTTP 线程读；只交换整帧引用。"""

    def __init__(self):
        self.lock = threading.Lock()
        self.frame = None
        self.updated_mono = 0.0
        self.alive = True
        self.stop = threading.Event()

    def publish(self, frame):
        with self.lock:
            self.frame = frame
            self.updated_mono = time.monotonic()

    def latest(self):
        with self.lock:
            return self.frame, self.updated_mono


DEBUG_PAGE = r'''<!doctype html>
<html lang="zh">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>运行监控 · 调试页（非正式）</title>
<style>
  :root { color-scheme: light dark; }
  body { font: 14px/1.5 -apple-system, "Segoe UI", "Noto Sans SC", sans-serif;
         margin: 0; padding: 16px; background: #0f172a; color: #e2e8f0; }
  h1 { font-size: 18px; margin: 0 0 8px; }
  h2 { font-size: 14px; margin: 0 0 8px; color: #93c5fd; }
  .tag { font-size: 12px; padding: 1px 6px; border: 1px solid #475569;
         border-radius: 4px; color: #94a3b8; margin-left: 8px; }
  .banner { padding: 10px 12px; border-radius: 6px; background: #1e293b;
            border: 1px solid #334155; margin-bottom: 14px; }
  .banner.stale { border-color: #dc2626; background: #2a1215; }
  .grid { display: grid; grid-template-columns: repeat(auto-fit, minmax(340px, 1fr)); gap: 12px; }
  section { background: #111c33; border: 1px solid #1e293b; border-radius: 8px; padding: 12px; }
  .dot { display: inline-block; width: 9px; height: 9px; border-radius: 50%;
         margin-right: 7px; vertical-align: middle; background: #9ca3af; }
  ul { list-style: none; margin: 0; padding: 0; }
  li { padding: 3px 0; border-bottom: 1px dashed #1e293b; }
  .name { display: inline-block; min-width: 130px; color: #cbd5e1; }
  .why { color: #94a3b8; font-size: 12px; }
  table { width: 100%; border-collapse: collapse; }
  th, td { text-align: left; padding: 3px 4px; border-bottom: 1px dashed #1e293b; font-size: 12px; }
  th { color: #93c5fd; font-weight: 600; }
  .meta { color: #64748b; font-size: 12px; margin-top: 12px; }
</style>
</head>
<body>
<h1>运行监控 · 调试页<span class="tag">非正式，仅供调试；正式页面另做</span></h1>
<div id="banner" class="banner">连接中…</div>
<div class="grid">
  <section><h2>进程（启动顺序）</h2><ul id="processes"></ul></section>
  <section><h2>话题频率</h2><table><thead><tr><th>话题</th><th>状态</th><th>Hz</th><th>期望</th><th>发布者</th><th>说明</th></tr></thead><tbody id="topics"></tbody></table></section>
  <section><h2>TF 链</h2><ul id="tf"></ul></section>
  <section><h2>导航</h2><div id="nav"></div></section>
  <section><h2>系统</h2><div id="system"></div></section>
</div>
<div id="meta" class="meta"></div>
<script>
const COLORS = {green:'#16a34a', yellow:'#ca8a04', red:'#dc2626', gray:'#9ca3af'};
let lastSeq = null, sameCount = 0;

function dot(status) {
  const span = document.createElement('span');
  span.className = 'dot';
  span.style.background = COLORS[status] || COLORS.gray;
  return span;
}
function row(parent, label, status, reason, extra) {
  const li = document.createElement('li');
  li.appendChild(dot(status));
  const name = document.createElement('span');
  name.className = 'name';
  name.textContent = label;
  li.appendChild(name);
  const why = document.createElement('span');
  why.className = 'why';
  why.textContent = (reason || '') + (extra ? ' · ' + extra : '');
  li.appendChild(why);
  parent.appendChild(li);
}
function clear(el) { while (el.firstChild) el.removeChild(el.firstChild); }

function render(frame, stale, error) {
  const banner = document.getElementById('banner');
  banner.className = stale ? 'banner stale' : 'banner';
  clear(banner);
  const processes = document.getElementById('processes');
  const topics = document.getElementById('topics');
  const tf = document.getElementById('tf');
  const nav = document.getElementById('nav');
  const system = document.getElementById('system');
  [processes, topics, tf, nav, system].forEach(clear);

  if (error) {
    banner.appendChild(dot('gray'));
    banner.appendChild(document.createTextNode('数据获取失败：' + error + '（页面置灰，不显示缓存/演示数据）'));
    document.getElementById('meta').textContent = '';
    return;
  }
  const color = (item) => stale ? 'gray' : (item && item.status) || 'gray';
  banner.appendChild(dot(color(frame.overall)));
  banner.appendChild(document.createTextNode(frame.overall.status + ' · ' + frame.overall.reason));
  if (stale) {
    banner.appendChild(document.createTextNode('  |  STALE：seq 已 ' + sameCount + ' 秒未增长，整页置灰'));
  }

  for (const [name, item] of Object.entries(frame.processes)) {
    row(processes, name, color(item), item.reason,
        item.rss_mb == null ? '' : 'rss ' + item.rss_mb + ' MB');
  }
  for (const [name, item] of Object.entries(frame.topics)) {
    const tr = document.createElement('tr');
    const cells = [name, null, item.hz == null ? '-' : item.hz.toFixed(2),
                   item.expected_hz.toFixed(2), String(item.publishers), item.reason];
    cells.forEach((value, index) => {
      const td = document.createElement('td');
      if (index === 1) { td.appendChild(dot(color(item))); td.appendChild(document.createTextNode(' ' + item.status)); }
      else { td.textContent = value; }
      tr.appendChild(td);
    });
    topics.appendChild(tr);
  }
  for (const [name, item] of Object.entries(frame.tf)) {
    row(tf, name, color(item), item.reason,
        item.age_s == null ? '' : 'age ' + item.age_s + ' s');
  }
  row(nav, 'action_server', color(frame.nav.action_server),
      frame.nav.action_server.reason, 'pubs ' + frame.nav.action_server.publishers);
  row(nav, 'goal_status', color(frame.nav.goal_status),
      frame.nav.goal_status.reason, frame.nav.goal_status.last_status_name || '');
  for (const [name, item] of Object.entries(frame.nav.lifecycle)) {
    row(nav, 'lifecycle.' + name, color(item), item.reason, '');
  }
  const sys = frame.system;
  row(system, 'CPU', color(sys), 'cpu ' + (sys.cpu_percent == null ? '-' : sys.cpu_percent + '%'),
      'mem ' + (sys.mem_percent == null ? '-' : sys.mem_percent + '%') +
      ' · load1 ' + (sys.load1 == null ? '-' : sys.load1));
  document.getElementById('meta').textContent =
    'seq ' + frame.seq + ' · window ' + frame.window_s + ' s · ' +
    (frame.generated_at ? frame.generated_at.iso + ' (' + frame.generated_at.epoch + ')' : '-') +
    ' · ros_available=' + frame.ros_available;
}

async function tick() {
  try {
    const response = await fetch('/latest.json', {cache: 'no-store'});
    if (!response.ok) throw new Error('HTTP ' + response.status);
    const frame = await response.json();
    sameCount = (frame.seq === lastSeq) ? sameCount + 1 : 0;
    lastSeq = frame.seq;
    render(frame, sameCount >= 3, null);
  } catch (err) {
    render(null, true, err.message);
  }
  setTimeout(tick, 1000);
}
tick();
</script>
</body>
</html>
'''


def make_handler(state, static_dir):
    static_root = os.path.realpath(static_dir) if static_dir else None

    class Handler(BaseHTTPRequestHandler):
        server_version = 'monitor-collector/2'

        def _send(self, code, body, content_type):
            self.send_response(code)
            self.send_header('Content-Type', content_type)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Access-Control-Allow-Origin', '*')
            self.end_headers()
            self.wfile.write(body)

        def do_OPTIONS(self):
            self.send_response(204)
            self.send_header('Access-Control-Allow-Origin', '*')
            self.send_header('Access-Control-Allow-Methods', 'GET, HEAD, OPTIONS')
            self.send_header('Access-Control-Allow-Headers', '*')
            self.send_header('Content-Length', '0')
            self.end_headers()

        def do_GET(self):
            path = unquote(urlsplit(self.path).path)
            if path in ('/', '/index.html'):
                self._send(200, DEBUG_PAGE.encode('utf-8'), 'text/html; charset=utf-8')
                return
            if path == '/latest.json':
                frame, _updated = state.latest()
                if frame is None:
                    self._send(503, b'{"error":"no frame yet"}',
                               'application/json; charset=utf-8')
                    return
                body = json.dumps(frame, ensure_ascii=False, indent=2).encode('utf-8')
                self._send(200, body, 'application/json; charset=utf-8')
                return
            if path == '/healthz':
                frame, updated = state.latest()
                age = round(time.monotonic() - updated, 2) if updated else None
                body = json.dumps({
                    'alive': state.alive,
                    'seq': frame['seq'] if frame else 0,
                    'age_s': age,
                    'ros_available': frame['ros_available'] if frame else False,
                    'generated_at': frame['generated_at'] if frame else None,
                }, ensure_ascii=False).encode('utf-8')
                self._send(200, body, 'application/json; charset=utf-8')
                return
            if path == '/favicon.ico':
                self.send_response(204)
                self.end_headers()
                return
            if static_root and path.startswith('/static/'):
                relative = path[len('/static/'):]
                target = os.path.realpath(os.path.join(static_root, relative))
                if not (target == static_root or target.startswith(static_root + os.sep)):
                    self._send(403, b'forbidden', 'text/plain; charset=utf-8')
                    return
                if os.path.isfile(target):
                    with open(target, 'rb') as handle:
                        data = handle.read()
                    content_type = mimetypes.guess_type(target)[0] or 'application/octet-stream'
                    self._send(200, data, content_type)
                    return
                index_file = os.path.join(target, 'index.html')
                if os.path.isdir(target) and os.path.isfile(index_file):
                    with open(index_file, 'rb') as handle:
                        data = handle.read()
                    self._send(200, data, 'text/html; charset=utf-8')
                    return
            self._send(404, b'not found', 'text/plain; charset=utf-8')

        def log_message(self, fmt, *args):
            pass

    return Handler


def load_replay_frames(path):
    with open(path, encoding='utf-8') as handle:
        data = json.load(handle)
    frames = data if isinstance(data, list) else [data]
    if not frames or not all(isinstance(item, dict) for item in frames):
        raise ValueError('回放文件里没有 JSON 帧')
    return frames


def replay_loop(args, state, frames):
    """页面自测：循环回放指定 JSON，只改写 seq / generated_at / host。"""
    seq = 1
    index = 0
    try:
        while not state.stop.is_set():
            frame = dict(frames[index % len(frames)])
            frame['seq'] = seq
            frame['host'] = frame.get('host') or socket.gethostname()
            frame['generated_at'] = generated_at()
            frame['mode'] = 'replay'
            state.publish(frame)
            seq += 1
            index += 1
            state.stop.wait(1.0)
    finally:
        state.alive = False


def collector_loop(args, state, types, error):
    sampler = None
    seq = next_seq(args.out)
    try:
        while not state.stop.is_set():
            start = time.monotonic()
            try:
                if types is None:
                    previous = system_snapshot()
                    frame = unknown_frame(error, seq)
                    frame['mode'] = 'serve'
                    frame['system'] = build_system(previous, previous)
                else:
                    if sampler is None:
                        sampler = RosSampler(types)
                    frame = collect_ros_frame(types, seq, 1.0, sampler, 'serve')
            except Exception as exc:
                frame = unknown_frame(
                    'ROS 采样失败：%s: %s' % (type(exc).__name__, exc), seq)
                frame['mode'] = 'serve'
            frame = finalize(frame)
            try:
                write_atomic(args.out, frame)
            except OSError as exc:
                print('[WARN] 写 %s 失败：%s' % (args.out, exc), file=sys.stderr)
            state.publish(frame)
            seq += 1
            elapsed = time.monotonic() - start
            state.stop.wait(max(0.0, 1.0 - elapsed))
    finally:
        state.alive = False
        if sampler is not None:
            sampler.shutdown()


def run_serve(args, types, error):
    static_dir = None
    if args.static_dir:
        if not os.path.isdir(args.static_dir):
            print('--static-dir 不存在：%s' % args.static_dir, file=sys.stderr)
            return 2
        static_dir = os.path.abspath(args.static_dir)

    state = CollectorState()
    replay_frames = None
    if args.replay:
        try:
            replay_frames = load_replay_frames(args.replay)
        except Exception as exc:
            print('--replay 读取失败：%s' % exc, file=sys.stderr)
            return 2
    if replay_frames is not None:
        thread = threading.Thread(
            target=replay_loop, args=(args, state, replay_frames), daemon=True)
    else:
        thread = threading.Thread(
            target=collector_loop, args=(args, state, types, error), daemon=True)
    thread.start()

    try:
        server = ThreadingHTTPServer(('0.0.0.0', args.serve),
                                     make_handler(state, static_dir))
    except OSError as exc:
        state.stop.set()
        thread.join(timeout=2)
        print('端口 %d 绑定失败：%s' % (args.serve, exc), file=sys.stderr)
        return 2
    server.timeout = 0.5

    def _stop(_signum, _frame):
        state.stop.set()

    previous_int = signal.signal(signal.SIGINT, _stop)
    previous_term = signal.signal(signal.SIGTERM, _stop)
    previous_break = None
    if hasattr(signal, 'SIGBREAK'):  # Windows 控制台的 Ctrl-Break 也当作退出
        previous_break = signal.signal(signal.SIGBREAK, _stop)

    print('serving http://0.0.0.0:%d  ( /  /latest.json  /healthz%s%s )' % (
        args.serve, '  /static/' if static_dir else '',
        '  replay=%s' % args.replay if args.replay else ''))
    print('Ctrl-C 退出')
    try:
        while not state.stop.is_set():
            server.handle_request()
    finally:
        state.stop.set()
        server.server_close()
        thread.join(timeout=5)
        signal.signal(signal.SIGINT, previous_int)
        signal.signal(signal.SIGTERM, previous_term)
        if previous_break is not None:
            signal.signal(signal.SIGBREAK, previous_break)
    print('[STOP] collector 已退出')
    return 0


def main():
    parser = argparse.ArgumentParser(description='运行监控采集端（schema v2）')
    parser.add_argument('--once', action='store_true', help='只采一帧后退出')
    parser.add_argument('--serve', nargs='?', const=8000, type=int, default=None,
                        metavar='PORT',
                        help='常驻 1 Hz 并起 HTTP 服务（默认 8000）')
    parser.add_argument('--static-dir', default=None,
                        help='额外静态目录，挂到 /static/ 下同源提供')
    parser.add_argument('--replay', default=None, metavar='FILE',
                        help='仅用于页面自测：循环回放该 JSON，不采样真实系统')
    parser.add_argument('--window', type=float, default=5.0,
                        help='--once 的采样窗口秒数（默认 5）')
    parser.add_argument('--out', default=DEFAULT_OUT, help='JSON 输出路径')
    args = parser.parse_args()

    if args.once and args.serve is not None:
        print('--once 与 --serve 不能同时使用', file=sys.stderr)
        return 2
    if not args.once and args.serve is None:
        print('需要 --once 或 --serve [PORT]', file=sys.stderr)
        return 2
    if args.window <= 0:
        print('--window 必须大于 0', file=sys.stderr)
        return 2
    if args.serve is not None and not 1 <= args.serve <= 65535:
        print('--serve 端口需在 1..65535', file=sys.stderr)
        return 2
    if args.replay and args.serve is None:
        print('--replay 只能与 --serve 一起使用（仅用于页面自测）', file=sys.stderr)
        return 2

    types, error = load_ros_types()
    if args.serve is not None:
        return run_serve(args, types, error)

    previous = system_snapshot()
    seq = next_seq(args.out)

    if types is None:
        frame = unknown_frame(error, seq)
        frame['system'] = build_system(previous, previous)
        stamp = frame['generated_at']['iso']
        events = ['%s: %s' % (path, item.get('reason', ''))
                  for path, item in collect_leaves(frame)
                  if item.get('status') in (RED, YELLOW)]
        frame['events'] = [{'t': stamp, 'text': error}] + [
            {'t': stamp, 'text': text} for text in events]
    else:
        sampler = None
        try:
            sampler = RosSampler(types)
            sampler.sample(args.window)
            system = build_system(previous, system_snapshot())
            system['rtf'] = sampler.rtf
            frame = {
                'schema': SCHEMA_VERSION,
                'seq': seq,
                'generated_at': generated_at(),
                'mode': 'once',
                'window_s': args.window,
                'rtf': sampler.rtf,
                'ros_available': True,
                'overall': {'status': GRAY, 'reason': '未汇总'},
                'processes': build_processes(),
                'topics': sampler.build_topics(args.window),
                'tf': sampler.build_tf(),
                'nav': sampler.build_nav(),
                'system': system,
                'series': {'window_s': args.window, 'step_s': STEP_S,
                           'topics': sampler.series},
                'events': [],
            }
        except Exception as exc:
            frame = unknown_frame('ROS 采样失败：%s: %s' % (type(exc).__name__, exc), seq)
            frame['system'] = build_system(previous, system_snapshot())
        finally:
            if sampler is not None:
                sampler.shutdown()

    frame = finalize(frame)
    write_atomic(args.out, frame)
    print_frame(frame, args.out)
    return 0


if __name__ == '__main__':
    sys.exit(main())
