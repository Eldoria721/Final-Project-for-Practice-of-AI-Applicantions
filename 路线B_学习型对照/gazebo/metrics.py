#!/usr/bin/env python3
"""同场部署的统一指标计算（PPO 与 DWB 用同一套口径）。

从记录的 odom 轨迹（相对出生点）重建 map 系轨迹，并按**与训练环境相同的几何**
计算五项指标：
    成功率 / 平均导航时间 / 平均路径长度 / 碰撞率 / 平均最小障碍距离

统一判据（对两种方法完全一致）：
    * 碰撞：轨迹上任一时刻"车心到最近障碍表面的距离" < 0（车体与障碍重叠）；
    * 成功：末点与目标距离 < 0.30 m 且全程无碰撞；
    * 时间：轨迹首末 sim 时间差；路径：各段欧氏距离之和；
    * 平均最小障碍距离：全程"每步到最近障碍表面距离"的均值。
"""

from __future__ import annotations

import csv
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from env.rmua19_field import BOXES, ROBOT_RADIUS  # noqa: E402

GOAL_RADIUS = 0.30

# 同场对照的场景集（与 run_all_scenarios.sh 保持一致）：name -> (start, goal)，map 系
SCENARIOS = {
    "A2B": ((-3.5, -2.0), (3.5, 2.0)),
    "B2A": ((-3.5, 2.0), (3.5, -2.0)),
    "bottom": ((-3.5, -2.0), (3.5, -2.0)),
    "top": ((3.5, 2.0), (-3.5, -2.0)),
    "corner": ((-3.5, 2.0), (3.0, 0.0)),
}

_B = np.array(BOXES, dtype=np.float64)
_XMIN = _B[:, 0] - _B[:, 2] / 2.0
_XMAX = _B[:, 0] + _B[:, 2] / 2.0
_YMIN = _B[:, 1] - _B[:, 3] / 2.0
_YMAX = _B[:, 1] + _B[:, 3] / 2.0


def clearance(x: np.ndarray, y: np.ndarray) -> np.ndarray:
    """车心到最近障碍表面的距离（数组化；<0 表示碰撞）。"""
    x = np.atleast_1d(np.asarray(x, dtype=np.float64))
    y = np.atleast_1d(np.asarray(y, dtype=np.float64))
    dx = np.maximum(np.maximum(_XMIN[None, :] - x[:, None], x[:, None] - _XMAX[None, :]), 0.0)
    dy = np.maximum(np.maximum(_YMIN[None, :] - y[:, None], y[:, None] - _YMAX[None, :]), 0.0)
    d = np.sqrt(dx * dx + dy * dy) - ROBOT_RADIUS
    return d.min(axis=1)


def load_traj(csv_path: str) -> dict:
    rows = []
    with open(csv_path, newline="") as f:
        for r in csv.DictReader(f):
            rows.append(r)
    t = np.array([float(r["t_sim"]) for r in rows])
    x = np.array([float(r["x"]) for r in rows])
    y = np.array([float(r["y"]) for r in rows])
    return {"t": t, "x": x, "y": y, "n": len(rows)}


def evaluate_run(csv_path: str, start, goal, status_file: str = None,
                 offset=(0.0, 0.0)) -> dict:
    """计算一次 run 的五项指标。

    注意：本机 `rmoss_gz_base/odometry_publisher` 发布的 odom 位姿**以世界系为原点**
    （实测首帧就是出生点坐标，而不是从 0 开始），故 odom ≈ map，默认不加偏移；
    `offset` 仅为其他里程计约定保留。
    """
    tr = load_traj(csv_path)
    if tr["n"] == 0:
        return {"valid": False, "reason": "empty trajectory"}

    # 丢弃开头的非法 (0,0) 采样：odom 尚未初始化时会发布默认全零位姿
    t, x, y = tr["t"], tr["x"], tr["y"]
    i0 = 0
    while i0 < len(x) - 1 and abs(x[i0]) < 1e-9 and abs(y[i0]) < 1e-9:
        i0 += 1
    t, x, y = t[i0:], x[i0:], y[i0:]
    if len(x) < 2:
        return {"valid": False, "reason": "trajectory too short after cleaning"}

    mx = x + offset[0]
    my = y + offset[1]
    cl = clearance(mx, my)

    collision = bool(cl.min() < 0.0)
    final_dist = float(np.hypot(goal[0] - mx[-1], goal[1] - my[-1]))
    success = bool(final_dist < GOAL_RADIUS and not collision)
    span = float(t[-1] - t[0])
    time_estimated = False
    if span <= 1e-3:
        # 个别运行的 odom 时间戳异常（仿真相对于该话题未推进），用记录频率估计
        span = (len(t) - 1) / 10.0
        time_estimated = True
    nav_time = span
    path_len = float(np.sum(np.hypot(np.diff(mx), np.diff(my))))

    out = {
        "valid": True,
        "n_steps": int(len(t)),
        "success": success,
        "collision": collision,
        "final_dist_to_goal": round(final_dist, 4),
        "navigation_time_s": round(nav_time, 3),
        "time_estimated": time_estimated,
        "path_length_m": round(path_len, 3),
        "mean_min_obstacle_dist_m": round(float(cl.mean()), 4),
        "min_obstacle_dist_m": round(float(cl.min()), 4),
        "final_x_map": round(float(mx[-1]), 3),
        "final_y_map": round(float(my[-1]), 3),
        "traj_map": np.stack([mx, my], axis=1),
        "clearance": cl,
        "t": t,
    }
    if status_file and os.path.exists(status_file):
        with open(status_file) as f:
            out["driver_status"] = json.load(f)
    return out


def summarize(results: list) -> dict:
    """把多个 run 汇总成五项指标（与原 2D 评测口径一致）。"""
    valid = [r for r in results if r.get("valid")]
    n = len(valid)
    if n == 0:
        return {"n_episodes": 0}
    succ = np.array([r["success"] for r in valid])
    coll = np.array([r["collision"] for r in valid])
    times = np.array([r["navigation_time_s"] for r in valid])
    paths = np.array([r["path_length_m"] for r in valid])
    mins = np.array([r["mean_min_obstacle_dist_m"] for r in valid])
    return {
        "n_episodes": n,
        "success_rate": float(succ.mean()),
        "collision_rate": float(coll.mean()),
        "timeout_rate": float((~succ & ~coll).mean()),
        "mean_navigation_time_s": float(times.mean()),
        "mean_path_length_m": float(paths.mean()),
        "mean_min_obstacle_dist_m": float(mins.mean()),
        "std_navigation_time_s": float(times.std()),
        "std_path_length_m": float(paths.std()),
        "mean_navigation_time_s_success_only":
            float(times[succ].mean()) if succ.any() else None,
        "mean_path_length_m_success_only":
            float(paths[succ].mean()) if succ.any() else None,
    }
