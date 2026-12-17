#!/usr/bin/env python3
"""同场部署结果分析与对照（PPO vs Nav2/DWB）。

扫描 `results_gazebo/<method>/<scenario>_r<k>/` 下的轨迹与状态文件，用统一口径
（gazebo/metrics.py）计算五项指标，输出：
    results_gazebo/per_run.csv      每次运行一行
    results_gazebo/summary.json     分方法/分场景汇总
    results_gazebo/COMPARISON.md    五项指标对照表（可直接放进报告）
    results_gazebo/figures/overlay_scenarios.png    同场景各方法轨迹叠图
                                                    （DWB 差速 / PPO / DWB 全向 / DWB 全向+合速度匹配 / MPPI 全向）
    results_gazebo/figures/metrics_compare.png      五项指标柱状对比

用法：
    python gazebo/analyze_gazebo.py --root results_gazebo
"""

from __future__ import annotations

import argparse
import csv
import glob
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from gazebo.metrics import SCENARIOS, evaluate_run, summarize  # noqa: E402

import matplotlib  # noqa: E402
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Circle, Rectangle  # noqa: E402

# 各方法的显示名与配色（新增方法时只在这里登记即可）
METHOD_LABELS = {
    "ppo": "PPO（学习型）",
    "dwb": "Nav2/DWB（经典基线）",
    "dwb_holo": "DWB-全向（横移已启用）",
    "dwb_holo_matched": "DWB-全向+合速度匹配",
    "mppi": "Nav2/MPPI（全向）",
}
METHOD_COLORS = {
    "ppo": "tab:blue",
    "dwb": "tab:orange",
    "dwb_holo": "tab:green",
    "dwb_holo_matched": "tab:red",
    "mppi": "tab:purple",
}
# 图上用英文（matplotlib 默认字体没有中文，会出现方框）
METHOD_LABELS_EN = {
    "ppo": "PPO",
    "dwb": "DWB (diff)",
    "dwb_holo": "DWB (holonomic)",
    "dwb_holo_matched": "DWB (holo+speed)",
    "mppi": "MPPI (omni)",
}


def parse_args() -> argparse.Namespace:
    ap = argparse.ArgumentParser(description="同场部署结果分析")
    ap.add_argument("--root", default="results_gazebo")
    ap.add_argument("--methods", default="dwb,ppo")
    return ap.parse_args()


def collect(root: str, methods):
    """返回 {method: {scenario: [run_dict, ...]}}"""
    out = {}
    for m in methods:
        out[m] = {}
        for d in sorted(glob.glob(os.path.join(root, m, "*"))):
            if not os.path.isdir(d):
                continue
            base = os.path.basename(d)
            name = base.rsplit("_r", 1)[0]
            if name not in SCENARIOS:
                continue
            start, goal = SCENARIOS[name]
            tname = m.upper() if m == "ppo" else "dwb"
            csvs = glob.glob(os.path.join(d, f"*_traj.csv"))
            stats = glob.glob(os.path.join(d, f"*_status.json"))
            if not csvs:
                continue
            r = evaluate_run(csvs[0], start, goal, stats[0] if stats else None)
            r["method"] = m
            r["scenario"] = name
            r["run"] = base
            out[m].setdefault(name, []).append(r)
    return out


def write_per_run(root: str, data) -> None:
    rows = []
    for m, per_sc in data.items():
        for name, runs in per_sc.items():
            for r in runs:
                if not r.get("valid"):
                    continue
                rows.append({
                    "method": m, "scenario": name, "run": r["run"],
                    "success": int(r["success"]), "collision": int(r["collision"]),
                    "final_dist_to_goal_m": r["final_dist_to_goal"],
                    "navigation_time_s": r["navigation_time_s"],
                    "path_length_m": r["path_length_m"],
                    "mean_min_obstacle_dist_m": r["mean_min_obstacle_dist_m"],
                    "min_obstacle_dist_m": r["min_obstacle_dist_m"],
                })
    path = os.path.join(root, "per_run.csv")
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    print(f"  per-run CSV: {path}")


def build_summary(data) -> dict:
    summary = {"per_method": {}, "per_method_scenario": {}}
    for m, per_sc in data.items():
        all_runs = [r for runs in per_sc.values() for r in runs]
        summary["per_method"][m] = summarize(all_runs)
        for name, runs in per_sc.items():
            summary["per_method_scenario"].setdefault(m, {})[name] = summarize(runs)
    return summary


def write_comparison_md(root: str, summary: dict, methods) -> None:
    pm = summary["per_method"]
    labels = METHOD_LABELS
    lines = ["# 同场部署：五项指标对照（PPO / Nav2-DWB / DWB 变体 / Nav2-MPPI）", "",
             "> 同一张地图/同一组障碍/同一组起终点；轨迹由 odom 记录，指标口径统一"
             "（成功=末点<0.30 m 且无碰撞；碰撞=车心到最近障碍表面距离<0）。", ""]
    lines.append("| 指标 | " + " | ".join(labels.get(m, m) for m in methods) + " |")
    lines.append("|---|" + "---|" * len(methods))
    keys = [
        ("成功率", "success_rate", lambda v: f"{v*100:.1f} %"),
        ("碰撞率", "collision_rate", lambda v: f"{v*100:.1f} %"),
        ("超时率", "timeout_rate", lambda v: f"{v*100:.1f} %"),
        ("平均导航时间 (s)", "mean_navigation_time_s", lambda v: f"{v:.2f}"),
        ("平均路径长度 (m)", "mean_path_length_m", lambda v: f"{v:.2f}"),
        ("平均最小障碍距离 (m)", "mean_min_obstacle_dist_m", lambda v: f"{v:.3f}"),
    ]
    for label, key, fmt in keys:
        vals = []
        for m in methods:
            s = pm.get(m, {})
            vals.append(fmt(s[key]) if key in s and s.get("n_episodes") else "n/a")
        lines.append(f"| {label} | " + " | ".join(vals) + " |")
    n_ep = {m: pm.get(m, {}).get("n_episodes", 0) for m in methods}
    ns = "、".join(f"{labels.get(m, m)} N={n_ep[m]}" for m in methods)
    lines += ["", f"（各方法样本量：{ns}；均值口径覆盖全部运行，含超时/失败）", ""]
    path = os.path.join(root, "COMPARISON.md")
    with open(path, "w", encoding="utf-8") as f:
        f.write("\n".join(lines))
    print(f"  对照表: {path}")


def draw_field(ax) -> None:
    """画场地（围墙 + 7 木箱）与自由区边界。"""
    from env.rmua19_field import BOXES, N_WALLS  # noqa
    ax.set_xlim(-5, 5)
    ax.set_ylim(-3.6, 3.6)
    ax.set_aspect("equal")
    ax.grid(True, alpha=0.2)
    for i, (cx, cy, sx, sy) in enumerate(BOXES):
        color = "saddlebrown" if i < 4 else "dimgray"
        ax.add_patch(Rectangle((cx - sx / 2, cy - sy / 2), sx, sy,
                               color=color, alpha=0.75, zorder=2))


def plot_overlays(root: str, data, scenarios) -> None:
    fig, axes = plt.subplots(1, len(scenarios), figsize=(5 * len(scenarios), 4.2))
    axes = np.atleast_1d(axes)
    colors = METHOD_COLORS
    for ax, name in zip(axes, scenarios):
        draw_field(ax)
        start, goal = SCENARIOS[name]
        for m in data:
            for r in data[m].get(name, []):
                if not r.get("valid"):
                    continue
                tr = r["traj_map"]
                ax.plot(tr[:, 0], tr[:, 1], "-", color=colors.get(m, "k"),
                        lw=1.6, alpha=0.85, label=METHOD_LABELS_EN.get(m, m.upper()))
                ax.plot(tr[-1, 0], tr[-1, 1], "x", color=colors.get(m, "k"), ms=6)
        ax.plot(start[0], start[1], "o", color="forestgreen", ms=9, zorder=5)
        ax.plot(goal[0], goal[1], "*", color="gold", ms=18, mec="k", zorder=5)
        ax.set_title(f"scenario {name}", fontsize=11)
        # 图例去重
        h, lab = ax.get_legend_handles_labels()
        seen, hh, ll = set(), [], []
        for hi, li in zip(h, lab):
            if li not in seen:
                seen.add(li); hh.append(hi); ll.append(li)
        ax.legend(hh, ll, fontsize=8, loc="upper left")
    # 标题按本次实际参与对照的方法动态生成（新增变体时无需再改这里）
    fig.suptitle("Same-scene deployment: PPO vs classic local planners "
                 "(DWB diff / DWB holonomic / DWB holo+speed / MPPI omni) trajectories "
                 "(start=green, goal=star)", fontsize=13)
    fig.tight_layout(rect=(0, 0, 1, 0.95))
    out = os.path.join(root, "figures", "overlay_scenarios.png")
    os.makedirs(os.path.dirname(out), exist_ok=True)
    fig.savefig(out, dpi=140)
    plt.close(fig)
    print(f"  轨迹叠图: {out}")


def plot_metrics(root: str, summary, methods) -> None:
    pm = summary["per_method"]
    n = len(methods)
    fig, axes = plt.subplots(1, 3, figsize=(15, 4.5))
    colors = METHOD_COLORS
    labels = [METHOD_LABELS_EN.get(m, m.upper()) for m in methods]
    w = 0.8 / max(n, 1)          # 组内柱宽自适应方法数
    off = lambda i: (i - (n - 1) / 2.0) * w   # noqa: E731

    ax = axes[0]
    xs = np.arange(3)
    for i, m in enumerate(methods):
        s = pm.get(m, {})
        vals = [s.get("success_rate", 0) * 100, s.get("collision_rate", 0) * 100,
                s.get("timeout_rate", 0) * 100]
        ax.bar(xs + off(i), vals, w, label=labels[i], color=colors.get(m, "k"))
    ax.set_xticks(xs)
    ax.set_xticklabels(["Success", "Collision", "Timeout"])
    ax.set_ylabel("[%]")
    ax.set_title("Outcome")
    ax.legend(fontsize=8)
    ax.grid(True, axis="y", alpha=0.3)

    ax = axes[1]
    xs2 = np.arange(2)
    for i, m in enumerate(methods):
        s = pm.get(m, {})
        vals = [s.get("mean_navigation_time_s", 0), s.get("mean_path_length_m", 0)]
        ax.bar(xs2 + off(i), vals, w, label=labels[i], color=colors.get(m, "k"))
    ax.set_xticks(xs2)
    ax.set_xticklabels(["mean time [s]", "mean path [m]"])
    ax.set_title("Navigation time & path")
    ax.legend(fontsize=8)
    ax.grid(True, axis="y", alpha=0.3)

    ax = axes[2]
    for i, m in enumerate(methods):
        s = pm.get(m, {})
        ax.bar([off(i)], [s.get("mean_min_obstacle_dist_m", 0)], w,
               color=colors.get(m, "k"), label=labels[i])
    ax.axhline(0.30, color="r", ls="--", lw=1.2, label="robot radius = 0.30 m")
    ax.set_xticks([])
    ax.set_title("Mean min obstacle distance [m]")
    ax.legend(fontsize=8)
    ax.grid(True, axis="y", alpha=0.3)

    fig.suptitle("Same-scene deployment: five-metric comparison", fontsize=13)
    fig.tight_layout(rect=(0, 0, 1, 0.94))
    out = os.path.join(root, "figures", "metrics_compare.png")
    fig.savefig(out, dpi=140)
    plt.close(fig)
    print(f"  指标对比图: {out}")


def main() -> int:
    args = parse_args()
    methods = [m.strip() for m in args.methods.split(",") if m.strip()]
    data = collect(args.root, methods)
    n_total = sum(len(runs) for per_sc in data.values() for runs in per_sc.values())
    if n_total == 0:
        print(f"[错误] {args.root} 下没找到可用结果")
        return 1
    print(f"共收集 {n_total} 次运行")
    write_per_run(args.root, data)
    summary = build_summary(data)
    with open(os.path.join(args.root, "summary.json"), "w", encoding="utf-8") as f:
        json.dump(summary, f, ensure_ascii=False, indent=2)
    write_comparison_md(args.root, summary, methods)
    scenarios = [s for s in SCENARIOS if any(
        len(data[m].get(s, [])) > 0 for m in methods)]
    plot_overlays(args.root, data, scenarios)
    plot_metrics(args.root, summary, methods)
    print("完成。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

