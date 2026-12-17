#!/usr/bin/env python3
"""路线 B（学习型对照）：用 stable-baselines3 的 PPO 训练端到端局部避障策略。

关键设计（对应提示词"第三步：训练"）：
    * 8 个并行环境（SubprocVecEnv，真并行；CPU 上可用，有 GPU 可加到 16）。
    * VecNormalize(norm_obs=True, norm_reward=True, clip_obs=10.0) 包装训练环境；
      评估环境共享同一套观测统计（EvalCallback 会自动 sync）。
    * PPO(MlpPolicy)：lr=3e-4, n_steps=1024, batch_size=64, n_epochs=10,
      gamma=0.99, gae_lambda=0.95, ent_coef=0.01。
    * EvalCallback：每 5 万步评估 20 个 episode（deterministic）；
      并用 StopTrainingOnNoModelImprovement 连续 5 次无提升早停。
    * 保存模型 + VecNormalize 统计（评估时必须加载 VecNormalize，否则观测分布偏移）。

用法：
    python train_ppo.py --timesteps 500000     # 先小规模验证全链路
    python train_ppo.py --timesteps 2000000    # 出正式结果

TensorBoard：
    tensorboard --logdir logs
"""

from __future__ import annotations

import argparse
import os
import time

import torch

from stable_baselines3 import PPO
from stable_baselines3.common.callbacks import (
    BaseCallback,
    EvalCallback,
    StopTrainingOnNoModelImprovement,
)
from stable_baselines3.common.env_util import make_vec_env
from stable_baselines3.common.vec_env import DummyVecEnv, SubprocVecEnv, VecNormalize

from env.omnidirectional_nav import OmnidirectionalNavEnv
from env.rmua19_field import Rmua19FieldEnv


def _make_field_real():
    """与真实 Gazebo 激光对齐的场地环境（原始表面测距 + 车身自遮挡扇区）。"""
    return Rmua19FieldEnv(lidar_inflate=False, self_occlusion_sector=(29, 36),
                          self_return=0.17)


# 环境注册表：
#   random      = 通用随机圆环境（算法可行性验证）
#   field       = RMUA19 场地（激光按"到车体外廓的间隙"建模）
#   field_real  = RMUA19 场地 + **真实激光**模型（同场部署用）
ENV_REGISTRY = {
    "random": OmnidirectionalNavEnv,
    "field": Rmua19FieldEnv,
    "field_real": _make_field_real,
}


def make_env(env_name: str):
    """环境工厂（模块级函数，便于 SubprocVecEnv 序列化）。"""
    return ENV_REGISTRY[env_name]()


class SaveVecNormalizeOnBest(BaseCallback):
    """每当 EvalCallback 发现新的最优模型时，同步保存当前 VecNormalize 统计。

    评估时必须用"与最优模型同一时刻"的观测统计，否则会出现观测分布偏移。
    """

    def __init__(self, save_path: str, verbose: int = 0) -> None:
        super().__init__(verbose)
        self.save_path = save_path

    def _on_step(self) -> bool:
        venv = self.model.get_vec_normalize_env()
        if venv is not None:
            os.makedirs(os.path.dirname(self.save_path) or ".", exist_ok=True)
            venv.save(self.save_path)
        return True


def parse_args() -> argparse.Namespace:
    ap = argparse.ArgumentParser(description="训练 PPO 全向底盘避障策略")
    ap.add_argument("--env", choices=list(ENV_REGISTRY), default="random",
                    help="训练环境：random=通用随机圆环境；field=与 Gazebo RMUA19 场地一致")
    ap.add_argument("--timesteps", type=int, default=500_000, help="总训练步数（默认 50 万验证）")
    ap.add_argument("--n-envs", type=int, default=8, help="并行环境数（CPU 默认 8，GPU 可 16）")
    ap.add_argument("--seed", type=int, default=0, help="随机种子")
    ap.add_argument("--logdir", type=str, default="logs", help="TensorBoard / 评估日志目录")
    ap.add_argument("--modeldir", type=str, default="models", help="模型保存目录")
    ap.add_argument("--eval-every", type=int, default=50_000, help="每多少步评估一次（以总步数计）")
    ap.add_argument("--eval-episodes", type=int, default=20, help="每次评估的 episode 数")
    ap.add_argument("--no-early-stop", action="store_true", help="关闭早停（跑满全部步数）")
    ap.add_argument("--vec", choices=["subproc", "dummy"], default="subproc", help="向量化环境类型")
    ap.add_argument("--device", choices=["cpu", "auto", "cuda"], default="cpu", help="PyTorch 设备")
    ap.add_argument("--run-name", type=str, default=None, help="TensorBoard 运行名")
    return ap.parse_args()


def main() -> int:
    from functools import partial

    args = parse_args()

    # 不同环境用不同子目录/文件名，避免互相覆盖
    if args.env == "random":
        modeldir, logdir = args.modeldir, args.logdir
        tag = "omnidirectional"
    else:
        modeldir = os.path.join(args.modeldir, args.env)
        logdir = os.path.join(args.logdir, args.env)
        tag = args.env
    os.makedirs(modeldir, exist_ok=True)
    os.makedirs(logdir, exist_ok=True)

    # CPU 训练线程数（避免 8 个子进程与 torch 争抢全部核心）
    torch.set_num_threads(max(1, os.cpu_count() // 2))
    device = args.device

    vec_cls = SubprocVecEnv if args.vec == "subproc" else DummyVecEnv
    run_name = args.run_name or f"ppo_{tag}_{args.timesteps//1000}k"
    env_factory = partial(make_env, args.env)

    print("=" * 70)
    print(f" 训练配置：env={args.env}  timesteps={args.timesteps:,}  n_envs={args.n_envs}  vec={args.vec}")
    print(f"           seed={args.seed}  device={device}  eval_every={args.eval_every}")
    print(f"           modeldir={modeldir}  logdir={logdir}")
    print("=" * 70)

    # 训练环境：N 个并行 + VecNormalize（观测/奖励标准化）
    train_env = make_vec_env(env_factory, n_envs=args.n_envs, seed=args.seed, vec_env_cls=vec_cls)
    train_env = VecNormalize(train_env, norm_obs=True, norm_reward=True, clip_obs=10.0)

    # 评估环境：单环境 + 只标准化观测（training=False，不更新统计）
    eval_env = make_vec_env(env_factory, n_envs=1, seed=args.seed + 10_000)
    eval_env = VecNormalize(eval_env, norm_obs=True, norm_reward=False, clip_obs=10.0, training=False)

    # EvalCallback 的 eval_freq 以"回调调用次数"计，每次 on_step 推进一个向量化步
    # （= n_envs 个真实环境步），故需除以 n_envs 才能得到"每 eval_every 个总步评估一次"。
    eval_freq = max(args.eval_every // args.n_envs, 1)

    save_norm_cb = SaveVecNormalizeOnBest(os.path.join(modeldir, "vec_normalize_best.pkl"))
    eval_cb_kwargs = dict(
        eval_env=eval_env,
        callback_on_new_best=save_norm_cb,
        best_model_save_path=modeldir,
        log_path=logdir,
        eval_freq=eval_freq,
        n_eval_episodes=args.eval_episodes,
        deterministic=True,
        verbose=1,
    )
    if args.no_early_stop:
        eval_cb = EvalCallback(**eval_cb_kwargs)
    else:
        stop_cb = StopTrainingOnNoModelImprovement(
            max_no_improvement_evals=5, min_evals=5, verbose=1)
        eval_cb = EvalCallback(callback_after_eval=stop_cb, **eval_cb_kwargs)

    # PPO 超参（提示词指定值）
    model = PPO(
        "MlpPolicy",
        train_env,
        learning_rate=3e-4,
        n_steps=1024,
        batch_size=64,
        n_epochs=10,
        gamma=0.99,
        gae_lambda=0.95,
        ent_coef=0.01,
        verbose=1,
        tensorboard_log=args.logdir,
        seed=args.seed,
        device=device,
    )

    t0 = time.time()
    model.learn(total_timesteps=args.timesteps, callback=eval_cb, tb_log_name=run_name)
    dt = time.time() - t0
    done_steps = int(model.num_timesteps)  # 可能因早停而小于 args.timesteps
    print(f"\n训练结束：实际 {done_steps:,} / 目标 {args.timesteps:,} 步，"
          f"用时 {dt:.1f} s（{done_steps/dt:.0f} steps/s）")

    # 保存最终模型 + 最终 VecNormalize 统计
    final_model = os.path.join(modeldir, f"ppo_{tag}_final.zip")
    final_venv = os.path.join(modeldir, f"vec_normalize_{tag}_final.pkl")
    model.save(final_model)
    train_env.save(final_venv)
    print(f"已保存：\n  最终模型: {final_model}\n  归一化统计: {final_venv}")
    print(f"  最优模型: {os.path.join(modeldir, 'best_model.zip')}（若早停/有提升）")
    print(f"  最优归一化: {os.path.join(modeldir, 'vec_normalize_best.pkl')}")
    print(f"  TensorBoard: tensorboard --logdir {logdir}")

    train_env.close()
    eval_env.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

