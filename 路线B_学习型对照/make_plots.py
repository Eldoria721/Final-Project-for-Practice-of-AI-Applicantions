#!/usr/bin/env python3
"""路线 B（学习型对照）：把评测轨迹画成代表性场景图。

读取 evaluate.py 产出的 results/eval_trajectories.npz，挑选成功 / 碰撞 / 超时
各若干代表性场景，画出场地、障碍、起终点与机器人轨迹，直观展示策略行为。

注：图内文字用英文，避免 Ubuntu 上 matplotlib 缺失中文字体导致的乱码；
      详细中文说明见 README.md 与 compare_with_dwb.md。

用法：
    python make_plots.py
    python make_plots.py --traj results/eval_trajectories.npz --per-category 3
"""

from __future__ import annotations

import argparse
import os

import matplotlib
matplotlib.use("Agg")  # 无显示环境（服务器/SSH）下也能出图
import matplotlib.pyplot as plt
from matplotlib.patches import Circle

import numpy as np


def parse_args() -> argparse.Namespace:
    ap = argparse.ArgumentParser(description="绘制代表性导航轨迹图")
    ap.add_argument("--traj", type=str, default="results/eval_trajectories.npz")
    ap.add_argument("--outdir", type=str, default="results/figures")
    ap.add_argument("--per-category", type=int, default=3, help="每类（成功/碰撞/超时）挑几个场景")
    return ap.parse_args()


def draw_episode(ax, ep: dict, label_axes: bool = True) -> str:
    """在给定坐标轴上画一个 episode（场地 + 障碍 + 轨迹 + 起终点）。"""
    ax.set_xlim(-5, 5)
    ax.set_ylim(-5, 5)
    ax.set_aspect("equal")
    ax.grid(True, alpha=0.2)

    # 障碍：前 static_count 个是静态（灰），其余是动态（红，显示 t=0 位置）
    # 若 episode 里带 box_sizes，则按矩形绘制（RMUA19 场地），否则按圆绘制
    box_sizes = ep.get("box_sizes")
    for i, (c, r) in enumerate(zip(ep["centers"], ep["radii"])):
        color = "dimgray" if i < ep["static_count"] else "tab:red"
        if box_sizes is not None:
            from matplotlib.patches import Rectangle
            sx, sy = box_sizes[i]
            ax.add_patch(Rectangle((c[0] - sx / 2, c[1] - sy / 2), sx, sy,
                                   color=color, alpha=0.6, zorder=2))
        else:
            ax.add_patch(Circle((c[0], c[1]), r, color=color, alpha=0.55, zorder=2))

    traj = np.asarray(ep["traj"])
    ax.plot(traj[:, 0], traj[:, 1], "-", color="tab:blue", lw=2.0, zorder=3)
    ax.plot(traj[0, 0], traj[0, 1], "o", color="forestgreen", ms=9, zorder=4)
    ax.plot(ep["goal"][0], ep["goal"][1], "*", color="gold", ms=20,
            markeredgecolor="k", markeredgewidth=0.5, zorder=5)
    ax.plot(traj[-1, 0], traj[-1, 1], "x", color="k", ms=9, zorder=4)

    if label_axes:
        ax.set_xlabel("x [m]")
        ax.set_ylabel("y [m]")

    status = "SUCCESS" if ep["success"] else ("COLLISION" if ep["collision"] else "TIMEOUT")
    title = f"seed={ep['seed']}  {status}  steps={ep['steps']}"
    ax.set_title(title, fontsize=10)
    return status


def pick(episodes: list, key: str, n: int) -> list:
    """按类别挑前 n 个（按 seed 升序，保证可复现）。"""
    chosen = [e for e in episodes if e[key]]
    chosen.sort(key=lambda e: e["seed"])
    return chosen[:n]


def main() -> int:
    args = parse_args()
    os.makedirs(args.outdir, exist_ok=True)

    data = np.load(args.traj, allow_pickle=True)
    episodes = list(data["episodes"])
    n = len(episodes)
    n_succ = sum(e["success"] for e in episodes)
    n_coll = sum(e["collision"] for e in episodes)
    n_to = sum(e["timed_out"] for e in episodes)
    print(f"共 {n} 个 episode：成功 {n_succ} / 碰撞 {n_coll} / 超时 {n_to}")

    representatives: list = []
    for key in ("success", "collision", "timed_out"):
        representatives += pick(episodes, key, args.per_category)

    # ---- 单场景大图 ----
    for ep in representatives:
        fig, ax = plt.subplots(figsize=(6, 6))
        status = draw_episode(ax, ep)
        # 图例
        handles = [
            plt.Line2D([], [], color="dimgray", marker="o", ls="", label="static obstacle"),
            plt.Line2D([], [], color="tab:red", marker="o", ls="", label="dynamic obstacle (t=0)"),
            plt.Line2D([], [], color="tab:blue", lw=2, label="PPO trajectory"),
            plt.Line2D([], [], color="forestgreen", marker="o", ls="", label="start"),
            plt.Line2D([], [], color="gold", marker="*", ls="", label="goal"),
        ]
        ax.legend(handles=handles, loc="upper right", fontsize=8, framealpha=0.9)
        out = os.path.join(args.outdir, f"traj_{status.lower()}_seed{ep['seed']}.png")
        fig.tight_layout()
        fig.savefig(out, dpi=140)
        plt.close(fig)
        print(f"  已保存 {out}")

    # ---- 总览网格 ----
    if representatives:
        ncols = 3
        nrows = int(np.ceil(len(representatives) / ncols))
        fig, axes = plt.subplots(nrows, ncols, figsize=(4.2 * ncols, 4.2 * nrows))
        axes = np.atleast_1d(axes).ravel()
        for ax, ep in zip(axes, representatives):
            draw_episode(ax, ep, label_axes=False)
        for ax in axes[len(representatives):]:
            ax.axis("off")
        fig.suptitle("PPO omnidirectional navigation - representative scenarios", fontsize=14)
        fig.tight_layout(rect=(0, 0, 1, 0.97))
        out = os.path.join(args.outdir, "trajectory_overview.png")
        fig.savefig(out, dpi=140)
        plt.close(fig)
        print(f"  已保存 {out}")

    print(f"图已输出到：{args.outdir}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
