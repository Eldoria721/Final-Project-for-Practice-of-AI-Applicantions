#!/usr/bin/env python3
"""从轨迹反算"车体系侧向速度"，用来证明"横移是否真的生效"。

口径（与 `results_gazebo/RESULTS_GAZEBO.md` 第 2.2 节表格一致）：
对同一次运行的轨迹 `(t_sim, x, y, yaw)` 做相邻差分求**世界系**速度，再用该段
中点姿态旋到**车体系**：

    vx_w = Δx/Δt,  vy_w = Δy/Δt
    vx_b =  cos(yaw)·vx_w + sin(yaw)·vy_w     （前进）
    vy_b = −sin(yaw)·vx_w + cos(yaw)·vy_w     （侧移）

- "移动步"定义：`|v| ≥ --moving-thresh`（默认 0.05 m/s），
  避免把 AMCL 定位抖动当成侧移；
- "有侧移的移动步"定义：`|vy_b| > --lat-thresh`（默认 0.05 m/s）。
- 轨迹开头 `(x, y) == (0, 0)` 的默认位姿（odom 未初始化）会被丢弃，
  与 `metrics.py` 的处理一致。

用法：
    python3 gazebo/lateral_stats.py --root results_gazebo \\
        --methods dwb,ppo,dwb_holo,dwb_holo_matched,mppi
"""
from __future__ import annotations

import argparse
import csv
import glob
import os

import numpy as np


def parse_args() -> argparse.Namespace:
    ap = argparse.ArgumentParser(description="车体系侧向速度统计（横移是否生效）")
    ap.add_argument("--root", default="results_gazebo")
    ap.add_argument("--methods", default="dwb,ppo,dwb_holo,dwb_holo_matched,mppi")
    ap.add_argument("--moving-thresh", type=float, default=0.05)
    ap.add_argument("--lat-thresh", type=float, default=0.05)
    return ap.parse_args()


def load_traj(path: str) -> np.ndarray:
    rows = []
    with open(path, newline="") as f:
        for r in csv.DictReader(f):
            try:
                rows.append((float(r["t_sim"]), float(r["x"]), float(r["y"]), float(r["yaw"])))
            except (KeyError, TypeError, ValueError):
                continue
    a = np.array(rows, dtype=float)
    if a.size == 0:
        return a
    # 丢弃开头的 (0,0) 默认位姿（odom 未初始化时节点会发布全零）
    keep = ~((np.abs(a[:, 1]) < 1e-9) & (np.abs(a[:, 2]) < 1e-9))
    return a[keep]


def lateral_of_run(a: np.ndarray, moving_thresh: float, lat_thresh: float):
    """返回 (|vy_b| 均值, |vy_b| 最大值, 有侧移的移动步占比) 或 None。"""
    if a.shape[0] < 3:
        return None
    t, x, y, yaw = a[:, 0], a[:, 1], a[:, 2], a[:, 3]
    dt = np.diff(t)
    ok = dt > 1e-3
    if ok.sum() < 2:
        return None
    dx, dy = np.diff(x)[ok], np.diff(y)[ok]
    dt = dt[ok]
    yaw_mid = 0.5 * (yaw[:-1] + yaw[1:])[ok]
    vx_w, vy_w = dx / dt, dy / dt
    vy_b = -np.sin(yaw_mid) * vx_w + np.cos(yaw_mid) * vy_w
    vx_b = np.cos(yaw_mid) * vx_w + np.sin(yaw_mid) * vy_w
    speed = np.hypot(vx_b, vy_b)
    moving = speed >= moving_thresh
    if moving.sum() == 0:
        return 0.0, 0.0, 0.0
    lat = np.abs(vy_b)[moving]
    return float(lat.mean()), float(np.abs(vy_b).max()), float((lat > lat_thresh).mean())


def main() -> int:
    args = parse_args()
    methods = [m.strip() for m in args.methods.split(",") if m.strip()]
    print(f"{'方法':<18} {'|vy| 均值 (m/s)':>15} {'|vy| 最大 (m/s)':>15} "
          f"{'有侧移的移动步占比':>18}  (n_runs)")
    skipped_all = {}
    for m in methods:
        per_run = []
        skipped = []
        for d in sorted(glob.glob(os.path.join(args.root, m, "*"))):
            if not os.path.isdir(d):
                continue
            csvs = sorted(glob.glob(os.path.join(d, "*_traj.csv")))
            if not csvs:
                skipped.append(os.path.basename(d) + "(无轨迹)")
                continue
            res = lateral_of_run(load_traj(csvs[0]), args.moving_thresh, args.lat_thresh)
            if res is None:
                skipped.append(os.path.basename(d) + "(时间戳冻结/样本过少)")
                continue
            per_run.append(res)
        skipped_all[m] = skipped
        if not per_run:
            print(f"{m:<18} {'--':>15} {'--':>15} {'--':>18}  (0)")
            continue
        arr = np.array(per_run)
        print(f"{m:<18} {arr[:, 0].mean():>15.3f} {arr[:, 1].max():>15.3f} "
              f"{arr[:, 2].mean() * 100:>17.1f}%  ({len(per_run)})")
    for m, sk in skipped_all.items():
        if sk:
            print(f"[跳过] {m}: " + "、".join(sk))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
