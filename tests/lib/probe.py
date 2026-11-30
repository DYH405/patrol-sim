#!/usr/bin/env python3
"""轮询与超时工具，供各探针复用。

约定：所有等待都有上限；到点返回 (False, 最后一次 actual)，绝不无限自旋。
"""

import signal
import time

import rclpy

# 单跑某个探针、或整阶段预检判 SKIP 时统一用这句话。
HINT = '系统未启动：先起 Gazebo 和主程序，再跑本阶段'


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
