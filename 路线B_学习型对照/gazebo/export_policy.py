#!/usr/bin/env python3
"""把 SB3 PPO 策略导出成"无 torch 依赖"的 .npz（供 ROS 2 节点纯 numpy 推理）。

为什么这么做：
    ROS 2 Humble 的 rclpy 装在系统 python3 上，而训练用的 torch/sb3 在 .venv 里。
    为避免在部署机上再装 torch，这里把 MLP 权值与 VecNormalize 统计导出为 npz，
    部署节点只需 `rclpy + numpy` 即可运行。

导出内容（MlpPolicy: 69 -> 64 -> 64 -> 3，tanh 激活，动作=clip(mean,-1,1)）：
    w0,b0,w2,b2, w_out,b_out : 三层全连接权重
    obs_mean, obs_var, clip_obs : VecNormalize 观测标准化统计
    meta : JSON 字符串（obs_dim/act_dim/vmax/wmax/max_range/n_rays 等）

用法：
    python gazebo/export_policy.py --model models/ppo_field_final.zip \
        --vec-normalize models/field/vec_normalize_field_final.pkl \
        --env field --out gazebo/policy_field.npz
    # 自检：导出的 numpy 前向与 model.predict 是否一致
    python gazebo/export_policy.py ... --selftest
"""

from __future__ import annotations

import argparse
import json
import os
import sys

import numpy as np

# 让脚本无论从哪里运行都能 import 到项目根的 env 包
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


def parse_args() -> argparse.Namespace:
    ap = argparse.ArgumentParser(description="导出 PPO 策略为 numpy npz")
    ap.add_argument("--model", required=True)
    ap.add_argument("--vec-normalize", required=True)
    ap.add_argument("--env", choices=["random", "field", "field_real"], default="field")
    ap.add_argument("--out", required=True, help="输出 .npz 路径")
    ap.add_argument("--selftest", action="store_true", help="与 model.predict 对比自检")
    return ap.parse_args()


def build_meta(env_name: str) -> dict:
    """观测/动作口径元数据（必须与训练环境一致）。"""
    if env_name in ("field", "field_real"):
        from env.rmua19_field import MAX_RANGE, N_RAYS, V_MAX, W_MAX
    else:
        from env.omnidirectional_nav import MAX_RANGE, N_RAYS, V_MAX, W_MAX
    return {
        "env": env_name, "obs_dim": N_RAYS + 5, "act_dim": 3,
        "n_rays": N_RAYS, "max_range": MAX_RANGE,
        "vmax": V_MAX, "wmax": W_MAX,
        "note": "obs=[lidar/max_range, (gx,gy)/max_range, (vx/vmax, vy/vmax, w/wmax)]",
    }


def main() -> int:
    args = parse_args()
    from stable_baselines3 import PPO
    from stable_baselines3.common.vec_env import DummyVecEnv, VecNormalize

    if args.env in ("field", "field_real"):
        from env.rmua19_field import Rmua19FieldEnv as EnvCls
    else:
        from env.omnidirectional_nav import OmnidirectionalNavEnv as EnvCls

    model = PPO.load(args.model, device="cpu")
    venv = VecNormalize.load(args.vec_normalize, DummyVecEnv([lambda: EnvCls()]))
    sd = model.policy.state_dict()

    data = {
        "w0": sd["mlp_extractor.policy_net.0.weight"].numpy(),
        "b0": sd["mlp_extractor.policy_net.0.bias"].numpy(),
        "w2": sd["mlp_extractor.policy_net.2.weight"].numpy(),
        "b2": sd["mlp_extractor.policy_net.2.bias"].numpy(),
        "w_out": sd["action_net.weight"].numpy(),
        "b_out": sd["action_net.bias"].numpy(),
        "obs_mean": np.asarray(venv.obs_rms.mean, dtype=np.float64),
        "obs_var": np.asarray(venv.obs_rms.var, dtype=np.float64),
        "clip_obs": np.asarray([float(venv.clip_obs)]),
        "meta": np.asarray([json.dumps(build_meta(args.env), ensure_ascii=False)]),
    }
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    np.savez(args.out, **data)
    print(f"已导出策略：{args.out}")
    print(f"  结构：{data['w0'].shape} -> {data['w2'].shape} -> {data['w_out'].shape}")
    print(f"  meta：{data['meta'][0]}")

    if args.selftest:
        meta = json.loads(str(data["meta"][0]))
        rng = np.random.default_rng(0)
        max_diff = 0.0
        for _ in range(200):
            obs = rng.normal(0, 1, size=meta["obs_dim"]).astype(np.float32)
            nobs = np.clip((obs - data["obs_mean"]) / np.sqrt(data["obs_var"] + 1e-8),
                           -float(data["clip_obs"]), float(data["clip_obs"])).astype(np.float32)
            h = np.tanh(nobs @ data["w0"].T + data["b0"])
            h = np.tanh(h @ data["w2"].T + data["b2"])
            a_np = np.clip(h @ data["w_out"].T + data["b_out"], -1.0, 1.0)
            a_sb, _ = model.predict(nobs, deterministic=True)
            max_diff = max(max_diff, float(np.max(np.abs(a_np - a_sb))))
        print(f"  自检：numpy 前向 vs SB3 predict 最大差异 = {max_diff:.2e}")
        assert max_diff < 1e-5, "导出策略与 SB3 不一致！"
        print("  自检通过 ✅")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
