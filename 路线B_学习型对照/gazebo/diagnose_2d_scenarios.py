#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""2D 对照诊断：把 Gazebo 的 5 个场景拿回 2D 环境再跑一遍，定位 PPO 失败的原因。

## 要回答的问题

Gazebo 同场对照里，PPO 在 `top` 场景（起点 (3.5, 2.0) → 目标 (-3.5, -2.0)）**3/3 全败**，
其它场景多数成功。这是：
    (a) **策略/训练分布问题** → 2D 里同样失败；还是
    (b) **Gazebo 特有**（定位漂移、摩擦、控制时延）→ 2D 里成功？

## 做法

在 `env/rmua19_field.py`（`lidar_inflate=True`，即部署时 `obs_source:=map` 的同口径观测）里，
用**同一个策略**、**完全相同的起点/目标**、**相同初始航向 `yaw=0`**（与 Gazebo 的
`spawn yaw:=0.0` 一致）跑确定性 rollout，统计结局。

注意：2D 环境默认 reset 会随机化初始航向，因此**必须显式传 `theta=0.0`**，否则不可比。

用法：
    .venv/bin/python gazebo/diagnose_2d_scenarios.py                  # 5 个场景各一次
    .venv/bin/python gazebo/diagnose_2d_scenarios.py --yaw-sweep top  # 再对 top 扫初始航向
"""

from __future__ import annotations

import argparse
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from env.rmua19_field import DT, N_WALLS, BOXES, Rmua19FieldEnv  # noqa: E402
from gazebo.metrics import SCENARIOS  # noqa: E402

import matplotlib  # noqa: E402
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Rectangle  # noqa: E402


def parse_args():
    ap = argparse.ArgumentParser(description="2D 场景诊断")
    ap.add_argument("--model", default="models/field/best_model.zip")
    ap.add_argument("--vec", default="models/field/vec_normalize_best.pkl")
    ap.add_argument("--yaw-sweep", default="", help="对指定场景扫初始航向（如 top）")
    ap.add_argument("--repeats", type=int, default=5,
                    help="每个场景重复次数（环境激光有噪声，需多次统计成功率）")
    ap.add_argument("--figure", default="results_gazebo/figures/diagnose_2d.png")
    return ap.parse_args()


def load_policy(model_path: str, vec_path: str):
    """返回 predict_fn：obs(未归一化) -> action。"""
    from stable_baselines3 import PPO
    from stable_baselines3.common.vec_env import DummyVecEnv, VecNormalize

    dummy = DummyVecEnv([lambda: Rmua19FieldEnv()])
    venv = VecNormalize.load(vec_path, dummy)
    model = PPO.load(model_path, device="cpu")
    obs_rms, clip_obs = venv.obs_rms, venv.clip_obs

    def predict(obs: np.ndarray) -> np.ndarray:
        nobs = np.clip((obs - obs_rms.mean) / np.sqrt(obs_rms.var + 1e-8),
                       -clip_obs, clip_obs).astype(np.float32)
        action, _ = model.predict(nobs, deterministic=True)
        return np.asarray(action, dtype=np.float64)

    return predict


def rollout(env, predict, start, goal, theta=0.0, seed=None):
    """从固定起点/目标/航向跑一次确定性 rollout，返回结果字典。

    注意：环境激光带高斯噪声（σ=0.01 m），所以即使起点/目标/航向完全固定，
    每次的噪声实现不同 → 结果可能不同。传 `seed` 可复现。
    """
    obs, _ = env.reset(seed=seed, options={"start": start, "goal": goal, "theta": theta})
    traj = [np.array([env.x, env.y])]
    min_clr, done, steps = [], False, 0
    while not done:
        obs, _, term, trunc, info = env.step(predict(obs))
        min_clr.append(float(info["min_obstacle_distance"]))
        traj.append(np.array([env.x, env.y]))
        steps += 1
        done = term or trunc
    return {
        "success": bool(info["is_success"]),
        "collision": bool(info["is_collision"]),
        "steps": steps,
        "time_s": round(steps * DT, 2),
        "final_dist": round(float(info["dist_to_goal"]), 3),
        "path_len": round(float(env.path_length), 2),
        "min_clr": round(min(min_clr), 3),
        "mean_clr": round(float(np.mean(min_clr)), 3),
        "traj": np.array(traj),
    }


def draw_field(ax):
    ax.set_xlim(-5, 5)
    ax.set_ylim(-3.6, 3.6)
    ax.set_aspect("equal")
    ax.grid(True, alpha=0.2)
    for i, (cx, cy, sx, sy) in enumerate(BOXES):
        ax.add_patch(Rectangle((cx - sx / 2, cy - sy / 2), sx, sy,
                               color="saddlebrown" if i < N_WALLS else "dimgray",
                               alpha=0.75, zorder=2))


def outcome_str(r) -> str:
    return "成功" if r["success"] else ("碰撞" if r["collision"] else "超时")


def main() -> int:
    args = parse_args()
    print("=" * 78)
    print(" 2D 场景诊断（env/rmua19_field.py，lidar_inflate=True，初始 yaw = 0）")
    print(f" model={args.model}")
    print("=" * 78)

    predict = load_policy(args.model, args.vec)
    env = Rmua19FieldEnv()
    N = max(1, args.repeats)

    def batch(start, goal, theta, tag):
        runs = [rollout(env, predict, start, goal, theta=theta, seed=1000 + k)
                for k in range(N)]
        ok = [r for r in runs if r["success"]]
        n_col = sum(r["collision"] for r in runs)
        detail = (f"时间={np.mean([r['time_s'] for r in ok]):5.2f}s "
                  f"路径={np.mean([r['path_len'] for r in ok]):5.2f}m "
                  f"末点={np.mean([r['final_dist'] for r in ok]):6.3f}m" if ok else "—")
        print(f"  {tag:34s} 成功 {len(ok)}/{N}  碰撞 {n_col}  超时 {N - len(ok) - n_col}"
              f"   [成功者均值 {detail}]")
        return runs

    results = {}
    print(f"\n 每个场景重复 {N} 次，初始 yaw = 0°（与 Gazebo 的 spawn yaw:=0.0 一致）")
    for name, (start, goal) in SCENARIOS.items():
        runs = batch(start, goal, 0.0,
                     f"{name:8s}({start[0]:5.1f},{start[1]:5.1f})->({goal[0]:5.1f},{goal[1]:5.1f})")
        results[name] = {"runs": runs, "traj": runs[0]["traj"],
                         "success": runs[0]["success"]}

    if args.yaw_sweep and args.yaw_sweep in SCENARIOS:
        start, goal = SCENARIOS[args.yaw_sweep]
        print(f"\n 初始航向扫描：{args.yaw_sweep}（Gazebo 用的就是 0°）")
        for deg in range(0, 360, 30):
            batch(start, goal, np.radians(deg), f"yaw={deg:3d}°")

    fig, axes = plt.subplots(1, len(SCENARIOS), figsize=(4.6 * len(SCENARIOS), 3.8))
    for ax, (name, (start, goal)) in zip(np.atleast_1d(axes), SCENARIOS.items()):
        draw_field(ax)
        v = results[name]
        n_ok = sum(r["success"] for r in v["runs"])
        r, tr = v["runs"][0], v["traj"]
        col = "tab:green" if r["success"] else "tab:red"
        ax.plot(tr[:, 0], tr[:, 1], "-", color=col, lw=1.8,
                label="success" if r["success"] else "fail")
        ax.plot(tr[-1, 0], tr[-1, 1], "x", color=col, ms=7)
        ax.plot(start[0], start[1], "o", color="forestgreen", ms=8, zorder=5)
        ax.plot(goal[0], goal[1], "*", color="gold", ms=17, mec="k", zorder=5)
        ax.set_title(f"{name}  ({n_ok}/{N} ok, yaw0={r['steps']} steps)", fontsize=9)
        ax.legend(fontsize=7, loc="upper left")
    fig.suptitle(f"2D diagnosis: deployed policy (final), same scenarios as Gazebo, "
                 f"yaw0=0, {N} repeats each", fontsize=12)
    fig.tight_layout(rect=(0, 0, 1, 0.94))
    os.makedirs(os.path.dirname(args.figure), exist_ok=True)
    fig.savefig(args.figure, dpi=130)
    plt.close(fig)
    print(f"\n 图：{args.figure}")

    with open("results_gazebo/diagnose_2d.json", "w", encoding="utf-8") as f:
        json.dump({name: {
            "n_repeats": N,
            "n_success": sum(r["success"] for r in v["runs"]),
            "n_collision": sum(r["collision"] for r in v["runs"]),
            "success_only": {k: round(float(np.mean([r[k] for r in v["runs"]
                                                     if r["success"]])), 3)
                             for k in ("time_s", "path_len", "final_dist", "mean_clr")}
            if any(r["success"] for r in v["runs"]) else None,
            "runs": [{kk: vv for kk, vv in r.items() if kk != "traj"}
                     for r in v["runs"]],
        } for name, v in results.items()}, f, ensure_ascii=False, indent=2)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
