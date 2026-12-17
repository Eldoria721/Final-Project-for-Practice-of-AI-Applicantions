#!/usr/bin/env python3
"""路线 B（学习型对照）：在 100 个固定随机种子的场景上评测 PPO 策略。

指标口径（与 Nav2 DWB 严格对齐，五项）：
    1. 成功率           到达目标且未碰撞的占比；
    2. 平均导航时间     平均 steps × dt（秒）；
    3. 平均路径长度     平均轨迹累计长度（米）；
    4. 碰撞率           发生碰撞的占比；
    5. 平均最小障碍距离 全程"每步到最近障碍表面距离"的均值（米）。

重要：加载模型时**必须**加载训练时的 VecNormalize 统计，否则观测分布偏移会
      导致策略性能严重下降。这里用保存好的 obs_rms 手动标准化（等价于
      VecNormalize(training=False) 的前向计算），从而可以对每个随机种子
      精确地 reset，无需依赖 VecEnv 的种子广播。

输出：
    results/eval_results.csv      每个 episode 一行
    results/eval_summary.json     五项指标汇总
    results/eval_trajectories.npz 轨迹 + 障碍布局（供 make_plots.py 画图）

用法：
    python evaluate.py                       # 默认用最优模型
    python evaluate.py --model models/ppo_omnidirectional_final.zip \
                       --vec-normalize models/vec_normalize_final.pkl
"""

from __future__ import annotations

import argparse
import csv
import json
import os

import numpy as np
from stable_baselines3 import PPO
from stable_baselines3.common.vec_env import VecNormalize, DummyVecEnv

from env.omnidirectional_nav import DT, OmnidirectionalNavEnv
from env.rmua19_field import Rmua19FieldEnv


def _make_field_real():
    return Rmua19FieldEnv(lidar_inflate=False, self_occlusion_sector=(29, 36), self_return=0.17)


ENV_REGISTRY = {"random": OmnidirectionalNavEnv, "field": Rmua19FieldEnv,
                "field_real": _make_field_real}


def normalize_obs(obs: np.ndarray, obs_rms, clip_obs: float, epsilon: float = 1e-8) -> np.ndarray:
    """与 SB3 VecNormalize(training=False) 完全一致的手动观测标准化。"""
    return np.clip((obs - obs_rms.mean) / np.sqrt(obs_rms.var + epsilon),
                   -clip_obs, clip_obs).astype(np.float32)


def parse_args() -> argparse.Namespace:
    ap = argparse.ArgumentParser(description="评测 PPO 全向底盘避障策略")
    ap.add_argument("--model", type=str, default="models/ppo_omnidirectional_final.zip",
                    help="策略模型路径（默认最终模型；可用 models/best_model.zip 选评估最优模型）")
    ap.add_argument("--vec-normalize", type=str, default="models/vec_normalize_final.pkl",
                    help="对应的 VecNormalize 统计路径（默认最终模型的统计）")
    ap.add_argument("--n-episodes", type=int, default=100, help="评测 episode 数（固定种子 0..N-1）")
    ap.add_argument("--seed0", type=int, default=0, help="起始随机种子")
    ap.add_argument("--outdir", type=str, default="results", help="输出目录")
    ap.add_argument("--device", choices=["cpu", "auto", "cuda"], default="cpu")
    ap.add_argument("--env", choices=list(ENV_REGISTRY), default="random",
                    help="评测环境：random=通用随机圆；field=与 Gazebo 场地一致")
    return ap.parse_args()


def _resolve(path: str, fallback: str) -> str:
    """默认文件不存在时回退到 final 版本。"""
    if os.path.exists(path):
        return path
    if fallback and os.path.exists(fallback):
        print(f"[提示] {path} 不存在，改用 {fallback}")
        return fallback
    raise FileNotFoundError(f"找不到模型/统计文件：{path}")


def main() -> int:
    args = parse_args()
    os.makedirs(args.outdir, exist_ok=True)

    model_path = _resolve(args.model, "models/ppo_omnidirectional_final.zip")
    venv_path = _resolve(args.vec_normalize, "models/vec_normalize_final.pkl")

    # 用 VecNormalize.load 拿到训练时的观测统计（关键！）
    EnvCls = ENV_REGISTRY[args.env]
    dummy = DummyVecEnv([lambda: EnvCls()])
    venv = VecNormalize.load(venv_path, dummy)
    obs_rms = venv.obs_rms
    clip_obs = venv.clip_obs
    model = PPO.load(model_path, device=args.device)

    print("=" * 70)
    print(f" 评测：model={model_path}")
    print(f"       vec_normalize={venv_path}  n_episodes={args.n_episodes}")
    print("=" * 70)

    env = EnvCls()
    rows: list = []
    episodes: list = []

    for ep in range(args.n_episodes):
        seed = args.seed0 + ep
        obs, info = env.reset(seed=seed)
        start = np.array([env.x, env.y])
        goal = np.array([env.goal_x, env.goal_y])
        init_centers = info["obstacle_centers"].copy()
        init_radii = info["obstacle_radii"].copy()
        static_count = info["static_count"]
        init_box_sizes = info.get("box_sizes")

        traj = [start.copy()]
        min_dists: list = []
        done = False
        steps = 0
        while not done:
            nobs = normalize_obs(obs, obs_rms, clip_obs)
            action, _ = model.predict(nobs, deterministic=True)
            obs, rew, term, trunc, info = env.step(action)
            min_dists.append(float(info["min_obstacle_distance"]))
            traj.append(np.array([env.x, env.y]))
            steps += 1
            done = term or trunc

        success = bool(info["is_success"])
        collision = bool(info["is_collision"])
        timed_out = bool((not success) and (not collision))
        nav_time = steps * DT
        path_len = float(info["path_length"])
        mean_min = float(np.mean(min_dists)) if min_dists else float("nan")

        rows.append({
            "seed": seed,
            "success": int(success),
            "collision": int(collision),
            "timed_out": int(timed_out),
            "steps": steps,
            "time_s": round(nav_time, 3),
            "path_length_m": round(path_len, 4),
            "mean_min_obstacle_dist_m": round(mean_min, 4),
        })
        episodes.append({
            "seed": seed,
            "traj": np.array(traj),
            "start": start,
            "goal": goal,
            "centers": init_centers,
            "radii": init_radii,
            "box_sizes": init_box_sizes,
            "static_count": static_count,
            "success": success,
            "collision": collision,
            "timed_out": timed_out,
            "steps": steps,
        })

    # ---- 写 CSV ----
    csv_path = os.path.join(args.outdir, "eval_results.csv")
    with open(csv_path, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)

    # ---- 汇总（五项指标）----
    succ = np.array([r["success"] for r in rows], dtype=bool)
    coll = np.array([r["collision"] for r in rows], dtype=bool)
    times = np.array([r["time_s"] for r in rows], dtype=float)
    paths = np.array([r["path_length_m"] for r in rows], dtype=float)
    mins = np.array([r["mean_min_obstacle_dist_m"] for r in rows], dtype=float)

    summary = {
        "model": model_path,
        "vec_normalize": venv_path,
        "n_episodes": args.n_episodes,
        "success_rate": float(succ.mean()),
        "collision_rate": float(coll.mean()),
        "timeout_rate": float((~succ & ~coll).mean()),
        "mean_navigation_time_s": float(times.mean()),
        "mean_path_length_m": float(paths.mean()),
        "mean_min_obstacle_dist_m": float(np.nanmean(mins)),
        # 仅成功回合的补充口径（对比 DWB 时常用）
        "mean_navigation_time_s_success_only": float(times[succ].mean()) if succ.any() else None,
        "mean_path_length_m_success_only": float(paths[succ].mean()) if succ.any() else None,
        "std_navigation_time_s": float(times.std()),
        "std_path_length_m": float(paths.std()),
    }
    json_path = os.path.join(args.outdir, "eval_summary.json")
    with open(json_path, "w", encoding="utf-8") as f:
        json.dump(summary, f, ensure_ascii=False, indent=2)

    # ---- 保存轨迹 + 障碍布局 ----
    traj_path = os.path.join(args.outdir, "eval_trajectories.npz")
    np.savez(traj_path, episodes=np.array(episodes, dtype=object))

    # ---- 打印五项指标表 ----
    print("\n" + "-" * 70)
    print(" 五项指标（100 个固定随机种子场景，确定性策略）")
    print("-" * 70)
    print(f" 1) 成功率              : {summary['success_rate']*100:6.1f} %")
    print(f" 2) 平均导航时间        : {summary['mean_navigation_time_s']:6.2f} s"
          f"   (±{summary['std_navigation_time_s']:.2f})")
    print(f" 3) 平均路径长度        : {summary['mean_path_length_m']:6.2f} m"
          f"   (±{summary['std_path_length_m']:.2f})")
    print(f" 4) 碰撞率              : {summary['collision_rate']*100:6.1f} %")
    print(f" 5) 平均最小障碍距离    : {summary['mean_min_obstacle_dist_m']:6.3f} m")
    print("-" * 70)
    print(f" 超时率                 : {summary['timeout_rate']*100:6.1f} %")
    if succ.any():
        print(f" 仅成功回合平均时间/路径: "
              f"{summary['mean_navigation_time_s_success_only']:.2f} s / "
              f"{summary['mean_path_length_m_success_only']:.2f} m")
    else:
        print(" 仅成功回合             : 无成功样本")
    print(f"\n 明细 CSV : {csv_path}")
    print(f" 汇总 JSON: {json_path}")
    print(f" 轨迹数据 : {traj_path}")

    env.close()
    venv.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

