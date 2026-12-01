#!/usr/bin/env python3
"""轮询与超时工具，供各探针复用。

约定：所有等待都有上限；到点返回 (False, 最后一次 actual)，绝不无限自旋。
"""

import signal
import time

import rclpy
from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy)

# 单跑某个探针、或整阶段预检判 SKIP 时统一用这句话。
HINT = '系统未启动：先起 Gazebo 和主程序，再跑本阶段'


def publishers(node, topic):
    """返回话题的发布端信息列表；图 API 不可用时返回空列表。"""
    try:
        return list(node.get_publishers_info_by_topic(topic))
    except (AttributeError, NotImplementedError):
        return []


def qos_summary(info):
    """把发布端 QoS 归纳成 ('reliable'|'best_effort', 'volatile'|'transient_local')。"""
    qos = info.qos_profile
    reliability = ('reliable' if qos.reliability == ReliabilityPolicy.RELIABLE
                   else 'best_effort')
    durability = ('transient_local' if qos.durability == DurabilityPolicy.TRANSIENT_LOCAL
                  else 'volatile')
    return reliability, durability


def qos_matching_publisher(node, topic, depth=10):
    """按发布端 QoS 造订阅端配置；没有发布者时退回 reliable + volatile。

    返回 (QoSProfile, 说明)。说明非空表示默认 reliable/volatile 与发布端不兼容，
    已按发布端调整——这就是“有数据但 QoS 不匹配”的现场证据。
    """
    infos = publishers(node, topic)
    if not infos:
        return QoSProfile(depth=depth), ''
    reliability, durability = qos_summary(infos[0])
    note = ''
    if reliability == 'best_effort':
        note = '发布端为 best_effort，默认 reliable 订阅收不到，已按发布端 QoS 订阅'
    qos = QoSProfile(
        depth=depth,
        reliability=(ReliabilityPolicy.RELIABLE if reliability == 'reliable'
                     else ReliabilityPolicy.BEST_EFFORT),
        durability=(DurabilityPolicy.TRANSIENT_LOCAL if durability == 'transient_local'
                    else DurabilityPolicy.VOLATILE),
    )
    return qos, note


def find_node(node, keyword):
    """按节点名末段匹配（兼容命名空间）；找不到返回 None。"""
    for name in node.get_node_names():
        if name.split('/')[-1] == keyword:
            return name
    return None


def remote_parameters(node, remote_node, names, timeout=2.0):
    """用 /<node>/get_parameters 服务读远端节点参数（Humble 没有 rclpy.parameter_client）。

    返回 (值字典, 错误说明)。任何异常/超时都转成错误说明，绝不抛出——
    读参数只影响 actual 的可读性，不能影响检查结论。
    """
    client = None
    try:
        from rcl_interfaces.srv import GetParameters
    except Exception as exc:  # pragma: no cover - 环境缺接口包时
        return {}, 'rcl_interfaces 不可用（%s）' % exc.__class__.__name__

    service = '%s/get_parameters' % remote_node.rstrip('/')
    if not service.startswith('/'):
        service = '/' + service
    try:
        client = node.create_client(GetParameters, service)
        if not client.wait_for_service(timeout_sec=timeout):
            return {}, '服务 %s 在 %.1f 秒内不可用' % (service, timeout)
        future = client.call_async(GetParameters.Request(names=list(names)))
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
        if not future.done():
            return {}, '调用 %s 超时（%.1f 秒）' % (service, timeout)
        response = future.result()
        if response is None:
            return {}, '调用 %s 无返回' % service
        values = {}
        for parameter, value in zip(names, response.values):
            if value.type == 3:      # DOUBLE
                rendered = '%.2f' % value.double_value
            elif value.type == 1:    # BOOL
                rendered = value.bool_value
            elif value.type == 2:    # INTEGER
                rendered = value.integer_value
            elif value.type == 4:    # STRING
                rendered = value.string_value
            else:
                rendered = '<type %d>' % value.type
            values[parameter] = rendered
        return values, ''
    except Exception as exc:
        return {}, '%s: %s' % (exc.__class__.__name__, exc)
    finally:
        if client is not None:
            try:
                node.destroy_client(client)
            except Exception:
                pass


def abort_on_sigint():
    """恢复 Python 默认 SIGINT 行为。

    rclpy.init() 会安装自己的处理器，把 Ctrl-C 变成 context shutdown，
    探针的 while 循环不看 context 状态，于是会一直跑到超时才结束。
    这里在 init 之后覆盖回 default_int_handler，让 Ctrl-C 立刻抛
    KeyboardInterrupt，由各探针 main() 以 130 退出。
    """
    signal.signal(signal.SIGINT, signal.default_int_handler)


def spin_until(node, predicate, timeout_sec, tick_sec=0.2):
    """反复 spin_once，直到 predicate() 返回 ok；超时返回 (False, 最后 actual)。"""
    deadline = time.monotonic() + timeout_sec
    actual = None
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=tick_sec)
        ok, actual = predicate()
        if ok:
            return True, actual
    return False, actual


def spin_for(node, seconds, tick_sec=0.2):
    """固定时长自旋，用于统计窗口内的增量。"""
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=tick_sec)
