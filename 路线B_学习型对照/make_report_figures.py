#!/usr/bin/env python3
"""路线 B：生成适合放进报告的汇总图（截图/图表）。

产出（默认在 results/figures/）：
    1. training_curves.png   训练曲线：回合奖励 / 成功率 / 评估奖励（来自 TensorBoard 日志）
    2. eval_summary.png      评测汇总：结果构成 + 三项连续指标
    3. env_render.png        环境"截图"：俯视图 + 64 束激光射线 + 障碍 + 策略轨迹

用法：
    python make_report_figures.py
    python make_report_figures.py --logdir logs --results results --outdir results/figures
"""

from __future__ import annotations

import argparse
import glob
import json
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle

import numpy as np


def parse_args() -> argparse.Namespace:
    ap = argparse.ArgumentParser(description="生成报告用汇总图")
    ap.add_argument("--logdir", default="logs")
    ap.add_argument("--results", default="results", help="含 eval_summary.json 的目录")
    ap.add_argument("--traj", default="results/eval_trajectories.npz")
    ap.add_argument("--model", default="models/ppo_omnidirectional_final.zip")
    ap.add_argument("--vec-normalize", default="models/vec_normalize_final.pkl")
    ap.add_argument("--outdir", default="results/figures")
    return ap.parse_args()


def _load_scalars(event_file: str):
    """读取一个 TensorBoard event 文件里的所有 scalar：{tag: (steps, values)}。"""
    from tensorboard.backend.event_processing.event_accumulator import EventAccumulator
    ea = EventAccumulator(event_file, size_guidance={"scalars": 0})
    ea.Reload()
    out = {}
    for tag in ea.Tags().get("scalars", []):
        events = ea.Scalars(tag)
        out[tag] = (np.array([e.step for e in events], dtype=float),
                    np.array([e.value for e in events], dtype=float))
    return out


def plot_training_curves(args) -> None:
    """把 500k / 2M 两次训练的曲线画在一张图上。"""
    runs = []
    for d in sorted(glob.glob(os.path.join(args.logdir, "*"))):
        files = glob.glob(os.path.join(d, "events.out.tfevents*"))
        if files and os.path.isdir(d):
            runs.append((os.path.basename(d), _load_scalars(sorted(files)[0])))
    if not runs:
        print("[警告] 未找到 TensorBoard event 文件，跳过训练曲线")
        return

    fig, axes = plt.subplots(2, 2, figsize=(12, 8))
    panels = [
        ("rollout/ep_rew_mean", "Rollout mean episode reward", "ep_rew_mean"),
        ("rollout/success_rate", "Rollout success rate", "success_rate"),
        ("eval/mean_reward", "Eval mean reward", "mean_reward"),
        ("eval/success_rate", "Eval success rate", "success_rate"),
    ]
    for ax, (tag, title, _) in zip(axes.ravel(), panels):
        any_data = False
        for name, sc in runs:
            if tag in sc:
                steps, vals = sc[tag]
                ax.plot(steps, vals, marker=".", ms=3, label=name)
                any_data = True
        ax.set_title(title)
        ax.set_xlabel("timesteps")
        ax.grid(True, alpha=0.3)
        if any_data:
            ax.legend(fontsize=8)
    fig.suptitle("PPO training curves (lightweight 2D omnidirectional env)", fontsize=14)
    fig.tight_layout(rect=(0, 0, 1, 0.97))
    out = os.path.join(args.outdir, "training_curves.png")
    fig.savefig(out, dpi=140)
    plt.close(fig)
    print(f"  已保存 {out}")


def plot_eval_summary(args) -> None:
    """结果构成 + 三项连续指标。"""
    with open(os.path.join(args.results, "eval_summary.json"), encoding="utf-8") as f:
        s = json.load(f)

    fig, axes = plt.subplots(1, 3, figsize=(15, 4.5))

    # (a) 结果构成
    ax = axes[0]
    labels = ["Success", "Collision", "Timeout"]
    vals = [s["success_rate"] * 100, s["collision_rate"] * 100, s["timeout_rate"] * 100]
    colors = ["#4caf50", "#e53935", "#ffb300"]
    bars = ax.bar(labels, vals, color=colors)
    for b, v in zip(bars, vals):
        ax.text(b.get_x() + b.get_width() / 2, v + 1, f"{v:.1f}%", ha="center", fontsize=10)
    ax.set_ylim(0, 105)
    ax.set_title(f"Outcome over {s['n_episodes']} fixed-seed episodes")
    ax.set_ylabel("[%]")
    ax.grid(True, axis="y", alpha=0.3)

    # (b) 时间与路径
    ax = axes[1]
    cats = ["mean\ntime [s]", "mean\npath [m]", "time(success)\n[s]", "path(success)\n[m]"]
    vals2 = [s["mean_navigation_time_s"], s["mean_path_length_m"],
             s["mean_navigation_time_s_success_only"] or 0.0,
             s["mean_path_length_m_success_only"] or 0.0]
    bars = ax.bar(cats, vals2, color="#1e88e5")
    for b, v in zip(bars, vals2):
        ax.text(b.get_x() + b.get_width() / 2, v + 0.1, f"{v:.2f}", ha="center", fontsize=9)
    ax.set_title("Navigation time & path length")
    ax.grid(True, axis="y", alpha=0.3)

    # (c) 最小障碍距离
    ax = axes[2]
    ax.bar(["mean min\nobstacle dist [m]"], [s["mean_min_obstacle_dist_m"]], color="#6d4c41")
    ax.axhline(0.35, color="r", ls="--", lw=1.5, label="safe_dist = 0.35 m")
    ax.text(0, s["mean_min_obstacle_dist_m"] + 0.02,
            f"{s['mean_min_obstacle_dist_m']:.3f}", ha="center", fontsize=10)
    ax.set_ylim(0, max(0.5, s["mean_min_obstacle_dist_m"] * 1.4))
    ax.set_title("Safety margin")
    ax.legend(fontsize=8)
    ax.grid(True, axis="y", alpha=0.3)

    fig.suptitle("PPO policy - evaluation on 100 fixed random seeds", fontsize=14)
    fig.tight_layout(rect=(0, 0, 1, 0.95))
    out = os.path.join(args.outdir, "eval_summary.png")
    fig.savefig(out, dpi=140)
    plt.close(fig)
    print(f"  已保存 {out}")


def _normalize(obs, obs_rms, clip_obs: float, eps: float = 1e-8) -> np.ndarray:
    return np.clip((obs - obs_rms.mean) / np.sqrt(obs_rms.var + eps),
                   -clip_obs, clip_obs).astype(np.float32)


def _draw_scene(ax, ep_state: dict, title: str) -> None:
    """俯视"截图"：场地 + 障碍 + 64 束激光 + 机器人 + 目标 + 已走轨迹。"""
    from matplotlib.patches import Rectangle

    ax.set_xlim(-5, 5)
    ax.set_ylim(-5, 5)
    ax.set_aspect("equal")
    ax.grid(True, alpha=0.2)
    ax.add_patch(Rectangle((-5, -5), 10, 10, fill=False, ec="k", lw=1.5))

    centers = ep_state["centers"]
    radii = ep_state["radii"]
    for i, (c, r) in enumerate(zip(centers, radii)):
        color = "dimgray" if i < ep_state["static_count"] else "tab:red"
        ax.add_patch(Circle((c[0], c[1]), r, color=color, alpha=0.7, zorder=2))

    x, y, th = ep_state["pose"]
    lidar = ep_state["lidar"]
    ang = ep_state["ray_angles"] + th
    hit_r = lidar * ep_state["max_range"]
    for a, d in zip(ang, hit_r):
        ax.plot([x, x + np.cos(a) * d], [y, y + np.sin(a) * d],
                color="tab:cyan", lw=0.5, alpha=0.6, zorder=3)

    traj = np.asarray(ep_state["traj"])
    if len(traj) > 1:
        ax.plot(traj[:, 0], traj[:, 1], "-", color="tab:blue", lw=1.8, zorder=4)

    ax.add_patch(Circle((x, y), ep_state["robot_radius"], color="royalblue", zorder=6))
    ax.arrow(x, y, 0.45 * np.cos(th), 0.45 * np.sin(th),
             head_width=0.16, color="navy", zorder=7, length_includes_head=True)
    ax.plot(ep_state["goal"][0], ep_state["goal"][1], "*", color="gold", ms=20,
            markeredgecolor="k", zorder=7)
    ax.set_title(title, fontsize=10)


def plot_env_render(args) -> None:
    """用训练好的策略跑一个场景，截取"开局 / 中途"两个状态做环境截图。"""
    from stable_baselines3 import PPO
    from stable_baselines3.common.vec_env import DummyVecEnv, VecNormalize
    from env.omnidirectional_nav import MAX_RANGE, ROBOT_RADIUS, OmnidirectionalNavEnv

    venv = VecNormalize.load(args.vec_normalize, DummyVecEnv([lambda: OmnidirectionalNavEnv()]))
    obs_rms, clip_obs = venv.obs_rms, venv.clip_obs
    model = PPO.load(args.model, device="cpu")

    env = OmnidirectionalNavEnv()
    obs, info = env.reset(seed=1)
    static_count = info["static_count"]
    goal = np.array([env.goal_x, env.goal_y])
    traj = [np.array([env.x, env.y])]

    def snapshot():
        lidar, _ = env._sensor_scan()
        return {
            "centers": env.all_centers.copy(),
            "radii": env.all_radii.copy(),
            "static_count": static_count,
            "pose": (env.x, env.y, env.theta),
            "lidar": np.asarray(lidar, dtype=float),
            "ray_angles": env.ray_angles,
            "max_range": MAX_RANGE,
            "robot_radius": ROBOT_RADIUS,
            "goal": goal,
            "traj": [p.copy() for p in traj],
        }

    states = [("t = 0.0 s (reset)", snapshot())]
    done, steps = False, 0
    while not done:
        nobs = _normalize(obs, obs_rms, clip_obs)
        action, _ = model.predict(nobs, deterministic=True)
        obs, rew, term, trunc, info = env.step(action)
        traj.append(np.array([env.x, env.y]))
        steps += 1
        if steps == 40 and not term:
            states.append((f"t = {steps*0.1:.1f} s (mid-episode)", snapshot()))
        done = term or trunc
    states.append((f"t = {steps*0.1:.1f} s (end)", snapshot()))

    chosen = [states[0], states[1] if len(states) > 2 else states[-1]]
    fig, axes = plt.subplots(1, 2, figsize=(11, 5.6))
    for ax, (title, st) in zip(axes, chosen):
        _draw_scene(ax, st, title)
    fig.suptitle("Environment 'screenshot': omnidirectional robot + 64-beam lidar (top view)",
                 fontsize=13)
    fig.tight_layout(rect=(0, 0, 1, 0.95))
    out = os.path.join(args.outdir, "env_render.png")
    fig.savefig(out, dpi=140)
    plt.close(fig)
    print(f"  已保存 {out}")


def main() -> int:
    args = parse_args()
    os.makedirs(args.outdir, exist_ok=True)
    print("生成报告用汇总图：")
    plot_training_curves(args)
    plot_eval_summary(args)
    plot_env_render(args)
    print(f"全部输出到：{args.outdir}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
