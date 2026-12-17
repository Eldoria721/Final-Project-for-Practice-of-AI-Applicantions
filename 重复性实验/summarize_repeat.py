#!/usr/bin/env python3
"""重复性实验统计：把 A→B 的 N 次运行汇总成"成功率统计表 + 指标分布图"。

用法：
    python3 summarize_repeat.py                    # 默认统计本目录 原始数据/A2B_n*
    python3 summarize_repeat.py --root . --out-prefix ""

产出（默认写到本目录）：
    成功率统计表.csv   每次运行一行（成功率/到达时间/终点误差/路径长度/离障…）
    统计摘要.csv       聚合指标（均值±标准差、Wilson 95% 置信区间）
    指标分布图.png     2×2：成功率+CI / 到达时间箱线 / 终点误差箱线 / 最小离障箱线
    轨迹叠图.png       N 条轨迹叠在同一张场地图上

指标口径（与先导实验、路线B 同场部署保持一致，报告里必须写清楚）：
    * 任务成功：`NavigateToPose` 动作返回 `succeeded`（= 先导实验的"SUCCEEDED"口径）；
    * 终点误差：末帧位姿与目标 B 的欧氏距离（`odom` 系，本车 odom ≈ map 系，见 metrics.py 说明）；
    * 到达时间：从**目标发出**（第一帧记录）到首次进入 0.15 m 容差的仿真时间；
    * 导航时间：从**第一帧记录**到**动作结束**（= 轨迹末帧）的仿真时间，**全样本可用**（n = N，
      包含未进入 0.15 m 容差的运行），因此是"到达时间"之外更完整的样本口径；
    * 路径长度：相邻帧欧氏距离累加；速度：相邻帧位移 / 时间差；
    * 最小离障：车心到最近障碍表面的距离（`env/rmua19_field.py` 的 BOXES，矩形），
      已减 `ROBOT_RADIUS = 0.30`；< 0 记碰撞（与 `gazebo/metrics.py` 完全同一函数思路）。
"""

from __future__ import annotations

import argparse
import csv
import glob
import json
import os
import sys

import numpy as np

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

HERE = os.path.dirname(os.path.abspath(__file__))
PROJ = os.path.join(os.path.dirname(HERE), "路线B_学习型对照")   # 与本目录同级的路线 B 代码
sys.path.insert(0, PROJ)
from env.rmua19_field import BOXES, N_WALLS, ROBOT_RADIUS  # noqa: E402

# --- 中文显示（本机可用字体：Noto Sans CJK / AR PL UMing） ---
plt.rcParams["font.sans-serif"] = ["Noto Sans CJK JP", "Noto Sans CJK SC",
                                   "AR PL UMing CN", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

START = (-3.5, -2.0)
GOAL = (3.5, 2.0)
TOL_REACH = 0.15          # 先导实验的"到达容差"（终点误差口径）
TOL_NAV2 = 0.25           # Nav2 `xy_goal_tolerance`（本工程参数，见 nav2_params.yaml）

_B = np.array(BOXES, dtype=np.float64)
_XMIN, _XMAX = _B[:, 0] - _B[:, 2] / 2, _B[:, 0] + _B[:, 2] / 2
_YMIN, _YMAX = _B[:, 1] - _B[:, 3] / 2, _B[:, 1] + _B[:, 3] / 2


def clearance(x: np.ndarray, y: np.ndarray) -> np.ndarray:
    """车心到最近障碍表面的距离（<0 = 车体与障碍重叠）。与 gazebo/metrics.py 同口径。"""
    x = np.atleast_1d(np.asarray(x, dtype=np.float64))
    y = np.atleast_1d(np.asarray(y, dtype=np.float64))
    dx = np.maximum(np.maximum(_XMIN[None, :] - x[:, None], x[:, None] - _XMAX[None, :]), 0.0)
    dy = np.maximum(np.maximum(_YMIN[None, :] - y[:, None], y[:, None] - _YMAX[None, :]), 0.0)
    return (np.sqrt(dx * dx + dy * dy) - ROBOT_RADIUS).min(axis=1)


def wilson_ci(k: int, n: int, z: float = 1.96) -> tuple:
    """二项比例的 Wilson 95% 置信区间（小样本比正态近似可靠，N=15 时尤其重要）。"""
    if n == 0:
        return (0.0, 1.0)
    p = k / n
    d = 1.0 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * np.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return (max(0.0, c - h), min(1.0, c + h))


def load_run(d: str) -> dict | None:
    """读一次运行（status json + traj csv），返回指标字典。"""
    csv_path = os.path.join(d, "dwb_traj.csv")
    st_path = os.path.join(d, "dwb_status.json")
    if not os.path.exists(csv_path):
        return None
    with open(csv_path, newline="") as f:
        rows = list(csv.DictReader(f))
    if len(rows) < 2:
        return None
    t = np.array([float(r["t_sim"]) for r in rows])
    x = np.array([float(r["x"]) for r in rows])
    y = np.array([float(r["y"]) for r in rows])
    # 丢弃开头 odom 未初始化时的全零位姿
    i0 = 0
    while i0 < len(x) - 1 and abs(x[i0]) < 1e-9 and abs(y[i0]) < 1e-9:
        i0 += 1
    t, x, y = t[i0:], x[i0:], y[i0:]
    dist = np.hypot(GOAL[0] - x, GOAL[1] - y)
    cl = clearance(x, y)

    dt = np.diff(t)
    ok = dt > 1e-3
    path = float(np.sum(np.hypot(np.diff(x), np.diff(y))))
    speed = np.hypot(np.diff(x), np.diff(y))[ok] / dt[ok] if ok.any() else np.array([0.0])

    # 到达时间：首次进入 0.15 m 容差（与先导实验口径一致）
    idx = np.where(dist < TOL_REACH)[0]
    arrival = float(t[idx[0]] - t[0]) if len(idx) else float("nan")

    status = {}
    if os.path.exists(st_path):
        with open(st_path) as f:
            status = json.load(f)
    return {
        "run": os.path.basename(d),
        "result": status.get("result", "?"),
        "task_success": status.get("result") == "succeeded",
        "reached_015": bool(len(idx)),
        "final_error_m": round(float(dist[-1]), 4),
        "arrival_time_s": None if np.isnan(arrival) else round(arrival, 3),
        "nav_time_s": round(float(t[-1] - t[0]), 3),
        "path_length_m": round(path, 3),
        "mean_speed_mps": round(float(speed.mean()), 3),
        "max_speed_mps": round(float(speed.max()), 3),
        "min_clearance_m": round(float(cl.min()), 4),
        "collision": bool(cl.min() < 0.0),
        "steps": int(len(t)),
        "traj": np.stack([x, y], axis=1),
    }


def plot_distribution(runs: list, summary: dict, out_png: str) -> None:
    """2×2 指标分布图。"""
    times = np.array([r["arrival_time_s"] for r in runs if r["arrival_time_s"] is not None])
    navts = np.array([r["nav_time_s"] for r in runs])
    errs = np.array([r["final_error_m"] for r in runs])
    clr = np.array([r["min_clearance_m"] for r in runs])
    paths = np.array([r["path_length_m"] for r in runs])
    k, n = summary["n_success"], summary["n_runs"]
    lo, hi = wilson_ci(k, n)

    fig, axes = plt.subplots(2, 2, figsize=(12, 9))

    # (a) 成功率 + Wilson 95% 置信区间（与先导实验 1/1 对照）
    ax = axes[0, 0]
    bars = ax.bar(["本次重复实验\n(N=%d)" % n, "先导实验\n(N=1)"], [k / n * 100, 100],
                  color=["tab:blue", "tab:gray"], alpha=0.75, width=0.5)
    ax.errorbar([0], [k / n * 100], yerr=[[k / n * 100 - lo * 100], [hi * 100 - k / n * 100]],
                fmt="none", ecolor="k", capsize=6, lw=1.2)
    vals = [k / n * 100, 100.0]
    labels = [f"{k}/{n} = {k / n * 100:.1f} %", "1/1 = 100 %"]
    for b, v, lab in zip(bars, vals, labels):
        ax.text(b.get_x() + b.get_width() / 2, v + 2, lab, ha="center", fontsize=10)
    ax.text(0.02, 0.97, f"Wilson 95 % CI  [{lo * 100:.1f} %, {hi * 100:.1f} %]",
            transform=ax.transAxes, ha="left", va="top", fontsize=8, color="dimgray")
    ax.set_ylim(0, 118)
    ax.set_ylabel("任务成功率 (%)")
    ax.set_title("(a) 成功率与置信区间（动作返回 SUCCEEDED 口径）")
    ax.grid(alpha=0.3, axis="y")

    # (b) 到达时间箱线图 + 散点（右：全样本导航时间，n = N）
    ax = axes[0, 1]
    bp = ax.boxplot([navts, times], labels=["导航时间\n(全样本)", "到达时间\n(进入 0.15 m)"],
                    widths=0.35, showmeans=True, patch_artist=True)
    for patch, col in zip(bp["boxes"], ["tab:blue", "tab:cyan"]):
        patch.set_facecolor(col); patch.set_alpha(0.45)
    ax.plot(np.ones_like(navts), navts, "o", color="tab:blue", alpha=0.7, ms=5)
    ax.plot(2 * np.ones_like(times), times, "o", color="tab:cyan", alpha=0.9, ms=5)
    ax.axhline(navts.mean(), color="tab:red", ls="--", lw=1,
               label=f"全样本均值 {navts.mean():.2f} s (n={len(navts)})")
    ax.axhline(times.mean(), color="tab:green", ls=":", lw=1,
               label=f"到达均值 {times.mean():.2f} s (n={len(times)})")
    ax.set_ylabel("时间 (s，仿真时间)")
    ax.set_title(f"(b) 导航时间（全样本 n={len(navts)}）与到达时间（n={len(times)}）")
    ax.legend(fontsize=8)
    ax.grid(alpha=0.3, axis="y")

    # (c) 终点误差箱线图 + 散点（0.15 / 0.25 m 参考线）
    ax = axes[1, 0]
    ax.boxplot([errs], labels=["终点误差"], widths=0.35, showmeans=True)
    ax.plot(np.ones_like(errs), errs, "o", color="tab:green", alpha=0.7, ms=5)
    ax.axhline(TOL_REACH, color="tab:red", ls="--", lw=1, label=f"先导口径容差 {TOL_REACH} m")
    ax.axhline(TOL_NAV2, color="tab:orange", ls=":", lw=1.2,
               label=f"Nav2 xy_goal_tolerance {TOL_NAV2} m")
    ax.set_ylabel("终点误差 (m)")
    ax.set_title(f"(c) 终点误差分布（均值 {errs.mean():.3f} ± {errs.std():.3f} m）")
    ax.legend(fontsize=8)
    ax.grid(alpha=0.3, axis="y")

    # (d) 最小离障箱线图（0 = 车体与障碍表面接触）
    ax = axes[1, 1]
    ax.boxplot([clr], labels=["全程最小离障"], widths=0.35, showmeans=True)
    ax.plot(np.ones_like(clr), clr, "o", color="tab:purple", alpha=0.7, ms=5)
    ax.axhline(0.0, color="tab:red", ls="--", lw=1, label="碰撞阈值（0 m）")
    ax.set_ylabel("最小离障 (m)")
    ax.set_title(f"(d) 全程最小离障分布（{int(np.sum(clr < 0))} 次碰撞）；"
                 f"路径长度 {paths.mean():.2f} ± {paths.std():.2f} m")
    ax.legend(fontsize=8)
    ax.grid(alpha=0.3, axis="y")

    fig.suptitle(f"重复性实验：固定 A({START[0]},{START[1]}) → B({GOAL[0]},{GOAL[1]})，"
                 f"共 {n} 次（RMUA19 Gazebo + Nav2/DWB 默认配置）", fontsize=13)
    fig.tight_layout(rect=(0, 0, 1, 0.96))
    fig.savefig(out_png, dpi=140)
    plt.close(fig)
    print(f"  已保存 {out_png}")


def plot_trajectories(runs: list, out_png: str) -> None:
    """把 N 条轨迹叠在场地几何上。"""
    fig, ax = plt.subplots(figsize=(11, 6.4))
    for i, (x0, y0, w, h) in enumerate(BOXES):
        ax.add_patch(Rectangle((x0 - w / 2, y0 - h / 2), w, h,
                               facecolor=("0.55" if i < N_WALLS else "tan"),
                               edgecolor="k", lw=0.8, alpha=0.85, zorder=2))
    cmap = plt.get_cmap("viridis")
    for i, r in enumerate(runs):
        tr = r["traj"]
        t = r["arrival_time_s"]
        ax.plot(tr[:, 0], tr[:, 1], "-", lw=1.3, alpha=0.85,
                color=cmap(i / max(1, len(runs) - 1)), zorder=3,
                label=f"{r['run']}（{t:.1f} s, e={r['final_error_m']:.3f} m）" if t else r["run"])
    ax.plot(*START, "o", color="tab:green", ms=12, mec="k", zorder=6, label="起点 A")
    ax.plot(*GOAL, "*", color="gold", ms=22, mec="k", zorder=6, label="目标 B")
    ax.set_aspect("equal")
    ax.set_xlabel("x (m, map 系)")
    ax.set_ylabel("y (m, map 系)")
    ax.set_title(f"重复性实验轨迹叠图（{len(runs)} 次）")
    ax.legend(fontsize=7, loc="center left", bbox_to_anchor=(1.01, 0.5))
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(out_png, dpi=140)
    plt.close(fig)
    print(f"  已保存 {out_png}")


def main() -> int:
    ap = argparse.ArgumentParser(description="重复性实验统计与绘图")
    ap.add_argument("--root", default=os.path.join(HERE, '..', '实验数据', '重复性实验'),
                    help="含 原始数据/ 的目录（默认：仓库根 实验数据/重复性实验/）")
    ap.add_argument("--pattern", default="A2B_*")
    ap.add_argument("--out-prefix", default="")
    args = ap.parse_args()

    dirs = sorted(d for d in glob.glob(os.path.join(args.root, "原始数据", args.pattern))
                  if os.path.isdir(d))
    runs = [r for r in (load_run(d) for d in dirs) if r]
    if not runs:
        print("未找到有效运行数据")
        return 1

    n = len(runs)
    k = sum(r["task_success"] for r in runs)
    times = np.array([r["arrival_time_s"] for r in runs if r["arrival_time_s"] is not None])
    navts = np.array([r["nav_time_s"] for r in runs])
    errs = np.array([r["final_error_m"] for r in runs])
    paths = np.array([r["path_length_m"] for r in runs])
    speeds = np.array([r["mean_speed_mps"] for r in runs])
    clr = np.array([r["min_clearance_m"] for r in runs])
    lo, hi = wilson_ci(k, n)

    print(f"有效运行 {n} 次：成功 {k} 次（{k / n * 100:.1f} %，Wilson 95 % CI "
          f"[{lo * 100:.1f} %, {hi * 100:.1f} %]）")
    print(f"  到达时间（进入 0.15 m）: {times.mean():.3f} ± {times.std():.3f} s "
          f"[{times.min():.2f}, {times.max():.2f}]，n={len(times)}")
    print(f"  导航时间（全样本 n={len(navts)}）: {navts.mean():.3f} ± {navts.std():.3f} s "
          f"[{navts.min():.2f}, {navts.max():.2f}]")
    print(f"  终点误差: {errs.mean():.3f} ± {errs.std():.3f} m "
          f"[{errs.min():.3f}, {errs.max():.3f}]")
    print(f"  路径长度: {paths.mean():.3f} ± {paths.std():.3f} m；平均速度 {speeds.mean():.3f} m/s")
    print(f"  全程最小离障: 均值 {clr.mean():.3f} m，最小 {clr.min():.3f} m，"
          f"碰撞 {int(np.sum(clr < 0))} 次")

    cols = ["run", "result", "task_success", "reached_015", "final_error_m",
            "arrival_time_s", "nav_time_s", "path_length_m", "mean_speed_mps",
            "max_speed_mps", "min_clearance_m", "collision", "steps"]
    out_csv = os.path.join(args.root, f"{args.out_prefix}成功率统计表.csv")
    with open(out_csv, "w", newline="", encoding="utf-8-sig") as f:
        w = csv.DictWriter(f, fieldnames=cols)
        w.writeheader()
        for r in runs:
            w.writerow({c: r[c] for c in cols})
    print(f"  已保存 {out_csv}")

    summary_rows = [
        ("运行次数 N", n, ""),
        ("任务成功次数", k, "动作返回 SUCCEEDED"),
        ("成功率", f"{k / n * 100:.1f} %",
         f"Wilson 95 % CI [{lo * 100:.1f} %, {hi * 100:.1f} %]"),
        ("进入 0.15 m 容差比例", f"{len(times) / n * 100:.1f} %", "先导实验的到达口径"),
        ("终点误差均值 (m)", f"{errs.mean():.3f}",
         f"± {errs.std():.3f}（min {errs.min():.3f} / max {errs.max():.3f}）"),
        ("到达时间均值 (s)", f"{times.mean():.2f}",
         f"± {times.std():.2f}（min {times.min():.2f} / max {times.max():.2f}），n={len(times)}"),
        ("导航时间均值 (s)", f"{navts.mean():.2f}",
         f"± {navts.std():.2f}（min {navts.min():.2f} / max {navts.max():.2f}），全样本 n={len(navts)}"),
        ("路径长度均值 (m)", f"{paths.mean():.2f}", f"± {paths.std():.2f}"),
        ("平均速度均值 (m/s)", f"{speeds.mean():.3f}", f"± {speeds.std():.3f}"),
        ("全程最小离障 (m)", f"{clr.min():.3f}",
         f"均值 {clr.mean():.3f}；碰撞 {int(np.sum(clr < 0))} 次"),
    ]
    out_sum = os.path.join(args.root, f"{args.out_prefix}统计摘要.csv")
    with open(out_sum, "w", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f)
        w.writerow(["指标", "取值", "备注"])
        w.writerows(summary_rows)
    print(f"  已保存 {out_sum}")

    summary = {"n_runs": n, "n_success": k}
    plot_distribution(runs, summary,
                      os.path.join(args.root, f"{args.out_prefix}指标分布图.png"))
    plot_trajectories(runs, os.path.join(args.root, f"{args.out_prefix}轨迹叠图.png"))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
