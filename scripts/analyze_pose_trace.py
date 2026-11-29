#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""从 run 目录里的 pose_trace.csv 复算定位误差指标。

用途
----
把「AMCL 自报位姿 vs Gazebo 真值」的逐点偏差算成可引用的指标，
供实验报告与论文表格使用。数字不手抄，一律由本脚本产生。

输入
----
一个或多个 run 目录（run_one_*），每个目录需含 pose_trace.csv。
列名约定：gt_x, gt_y, gt_yaw, amcl_x, amcl_y, amcl_yaw。
真值来自 /gazebo/model_states（见 scripts/capture_truth_pose.py），
不参与导航，因此这是外部参照而非自证。

指标定义
--------
位置误差 = hypot(amcl_x - gt_x, amcl_y - gt_y)，单位 m
yaw 误差 = |wrap(amcl_yaw - gt_yaw)|，单位度
  先归一化到 ±180° 再取绝对值：否则 ±π 附近的跳变会被记成 ~360° 的假值。
均值 = 算术平均；RMS = 均方根（对大误差更敏感，用于看尾部）；最大 = 极值。
末端指标另取 truth.log 一行：真值到目标点 (0,0)/yaw=1.5716 rad 的距离，
以及末端时刻 AMCL 与真值之差——这两项回答的是「停得准不准」，
与全程统计回答的「一路准不准」是两个问题，不能混写。

用法
----
  python3 scripts/analyze_pose_trace.py experiment_logs/run_one_ekf_20261129_170633
  python3 scripts/analyze_pose_trace.py experiment_logs/run_one_*
  python3 scripts/analyze_pose_trace.py --csv docs/experiments/ekf_ab_summary.csv \
      docs/experiments/data/ekf_ab_20261129/*/

分组均值：目录名形如 A1_.../B2_.../P3_... 时，取首字母作组别自动汇总；
不符合该约定则只输出逐轮结果。
"""

import argparse
import ast
import csv
import math
import os
import sys

# 目标点与目标航向：与 patrol_config.yaml 的终点一致
GOAL_X, GOAL_Y, GOAL_YAW = 0.0, 0.0, 1.5716


def wrap(angle):
    """把角度归一化到 (-pi, pi]。"""
    while angle > math.pi:
        angle -= 2 * math.pi
    while angle <= -math.pi:
        angle += 2 * math.pi
    return angle


def load_trace(path):
    """返回 [(位置误差, yaw 误差度), ...]，跳过 AMCL 尚未出现的行。"""
    pairs = []
    with open(path, newline="", encoding="utf-8", errors="replace") as fh:
        for row in csv.DictReader(fh):
            if not row.get("amcl_x"):
                continue
            try:
                gx, gy = float(row["gt_x"]), float(row["gt_y"])
                ax, ay = float(row["amcl_x"]), float(row["amcl_y"])
                gyaw, ayaw = float(row["gt_yaw"]), float(row["amcl_yaw"])
            except (KeyError, TypeError, ValueError):
                continue
            pairs.append((math.hypot(ax - gx, ay - gy),
                          abs(math.degrees(wrap(ayaw - gyaw)))))
    return pairs


def load_truth(path):
    """解析 truth.log 里的一行 gt={...} amcl={...}；失败返回 None。"""
    try:
        text = open(path, encoding="utf-8", errors="replace").read()
        gt = ast.literal_eval(text.split("gt=")[1].split(" amcl=")[0])
        am = ast.literal_eval(text.split("amcl=")[1])
        return gt, am
    except (OSError, IndexError, ValueError, SyntaxError):
        return None


def analyze(run_dir):
    """算一个 run 的全部指标，返回 dict；不可用返回 None。"""
    # 下划线开头的目录是归档用的分组容器（如 _failed/），不是 run，静默跳过
    if os.path.basename(run_dir.rstrip("/\\")).startswith("_"):
        return None
    trace = os.path.join(run_dir, "pose_trace.csv")
    if not os.path.isfile(trace):
        print(f"[skip] 无 pose_trace.csv: {run_dir}", file=sys.stderr)
        return None
    pairs = load_trace(trace)
    if not pairs:
        print(f"[skip] 无可配对样本: {run_dir}", file=sys.stderr)
        return None

    n = len(pairs)
    exy = [p[0] for p in pairs]
    eyaw = [p[1] for p in pairs]
    out = {
        "run": os.path.basename(run_dir.rstrip("/\\")),
        "n": n,
        "xy_mean": sum(exy) / n,
        "xy_rms": math.sqrt(sum(e * e for e in exy) / n),
        "xy_max": max(exy),
        "yaw_mean": sum(eyaw) / n,
        "yaw_max": max(eyaw),
        "end_xy": None, "end_yaw": None, "end_amcl_xy": None,
    }

    truth = load_truth(os.path.join(run_dir, "truth.log"))
    if truth:
        gt, am = truth
        out["end_xy"] = math.hypot(gt["x"] - GOAL_X, gt["y"] - GOAL_Y)
        out["end_yaw"] = abs(math.degrees(wrap(gt["yaw"] - GOAL_YAW)))
        out["end_amcl_xy"] = math.hypot(am["x"] - gt["x"], am["y"] - gt["y"])
    return out


def fmt(value, digits=3, width=0):
    """None 统一显示为 -，避免把「没算」看成 0。"""
    text = "-" if value is None else f"{value:.{digits}f}"
    return text.rjust(width) if width else text


def print_table(rows, groups):
    head = (f"{'run':28} {'n':>4} {'xy_mean':>8} {'xy_rms':>7} {'xy_max':>7} "
            f"{'yaw_mean':>9} {'yaw_max':>8} {'end_xy':>7} {'end_yaw':>8}")
    print(head)
    print("-" * len(head))
    for r in rows:
        print(f"{r['run'][:28]:28} {r['n']:4d} {r['xy_mean']:8.4f} {r['xy_rms']:7.4f} "
              f"{r['xy_max']:7.4f} {r['yaw_mean']:9.3f} {r['yaw_max']:8.3f} "
              f"{fmt(r['end_xy']):>7} {fmt(r['end_yaw'], 2):>8}")
    if groups:
        print()
        for name, sel in groups.items():
            k = len(sel)
            print(f"{name} mean(n={k}): xy={sum(s['xy_mean'] for s in sel)/k:.4f} "
                  f"rms={sum(s['xy_rms'] for s in sel)/k:.4f} "
                  f"yaw={sum(s['yaw_mean'] for s in sel)/k:.3f}")


def group_of(run_name):
    """A1_xxx -> A；B2_xxx -> B；不符合约定返回 None。"""
    head = run_name.split("_")[0]
    return head[0] if len(head) <= 2 and head[:1].isalpha() and head[1:].isdigit() else None


def main():
    parser = argparse.ArgumentParser(description="从 pose_trace.csv 复算定位误差指标")
    parser.add_argument("runs", nargs="+", help="run 目录（含 pose_trace.csv）")
    parser.add_argument("--csv", metavar="PATH", help="同时把逐轮结果写成 CSV")
    args = parser.parse_args()

    rows = [r for r in (analyze(d) for d in args.runs) if r]
    if not rows:
        print("没有任何可用的 run 目录。", file=sys.stderr)
        return 1

    groups = {}
    for r in rows:
        g = group_of(r["run"])
        if g:
            groups.setdefault(g, []).append(r)
    if len(groups) < 2:  # 单组或命名不合约定时不做组均值，免得误导
        groups = {}

    print_table(rows, groups)

    if args.csv:
        fields = ["run", "n", "xy_mean", "xy_rms", "xy_max",
                  "yaw_mean", "yaw_max", "end_xy", "end_yaw", "end_amcl_xy"]
        with open(args.csv, "w", newline="", encoding="utf-8") as fh:
            writer = csv.DictWriter(fh, fieldnames=fields, extrasaction="ignore")
            writer.writeheader()
            for r in rows:
                writer.writerow({k: ("" if r[k] is None else
                                     (f"{r[k]:.4f}" if isinstance(r[k], float) else r[k]))
                                 for k in fields})
        print(f"\n已写入 {args.csv}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
